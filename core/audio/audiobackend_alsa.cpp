#if USE_ALSA
#include "audiostream.h"
#include <alsa/asoundlib.h>
#include "cfg/cfg.h"
#include "cfg/option.h"
#include "oslib/oslib.h"
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>
#include <soundtouch/SoundTouch.h>

class AlsaAudioBackend : public AudioBackend
{
	snd_pcm_t *handle = nullptr;
	snd_pcm_uframes_t buffer_size = 0;
	snd_pcm_uframes_t period_size = 0;
	snd_pcm_t *handle_record = nullptr;

	// Output FIFO between the emulation thread (push) and the ALSA writer thread
	std::vector<u32> fifo;		// one u32 per stereo frame (2 x s16)
	size_t fifoRead = 0;
	size_t fifoWrite = 0;
	size_t fifoFill = 0;
	size_t primeFrames = 0;
	bool primed = false;
	bool writerRun = false;
	int underruns = 0;
	std::thread writer;
	std::mutex fifoMutex;
	std::condition_variable dataReady;
	std::condition_variable spaceReady;

	// Time-stretch (tempo change without pitch change), used by the writer thread only
	soundtouch::SoundTouch stretcher;
	static constexpr unsigned int STRETCH_OUT_FRAMES = 2048;
	static constexpr double MIN_TEMPO = 0.5;

public:
	AlsaAudioBackend()
		: AudioBackend("alsa", "Advanced Linux Sound Architecture") {}

	bool init() override
	{
		snd_pcm_hw_params_t *params;

		std::string device = config::loadStr("alsa", "device");

		int rc = -1;
		if (!device.empty() && device != "auto") {
			rc = snd_pcm_open(&handle, device.c_str(), SND_PCM_STREAM_PLAYBACK, 0);
			if (rc < 0)
				WARN_LOG(AUDIO, "ALSA: Cannot open device %s. Trying auto", device.c_str());
		}
		if (rc < 0)
		{
			INFO_LOG(AUDIO, "ALSA: trying to determine audio device");

			// trying default device
			device = "default";
			rc = snd_pcm_open(&handle, device.c_str(), SND_PCM_STREAM_PLAYBACK, 0);

			// "default" didn't work, try first device
			if (rc < 0)
			{
				device = "plughw:0,0,0";
				rc = snd_pcm_open(&handle, device.c_str(), SND_PCM_STREAM_PLAYBACK, 0);

				if (rc < 0)
				{
					device = "plughw:0,0";
					rc = snd_pcm_open(&handle, device.c_str(), SND_PCM_STREAM_PLAYBACK, 0);
				}
			}

			// first didn't work, try second
			if (rc < 0)
			{
				device = "plughw:1,0";
				rc = snd_pcm_open(&handle, device.c_str(), SND_PCM_STREAM_PLAYBACK, 0);
			}

			// try pulse audio backend
			if (rc < 0)
			{
				device = "pulse";
				rc = snd_pcm_open(&handle, device.c_str(), SND_PCM_STREAM_PLAYBACK, 0);
			}

			if (rc < 0)
				INFO_LOG(AUDIO, "ALSA: unable to automatically determine audio device.");
		}

		if (rc < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: unable to open PCM device %s: %s", device.c_str(), snd_strerror(rc));
			return false;
		}

		INFO_LOG(AUDIO, "ALSA: Successfully initialized \"%s\"", device.c_str());

		/* Allocate a hardware parameters object. */
		snd_pcm_hw_params_alloca(&params);

		/* Fill it in with default values. */
		rc=snd_pcm_hw_params_any(handle, params);
		if (rc < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Error:snd_pcm_hw_params_any %s", snd_strerror(rc));
			term();
			return false;
		}

		/* Set the desired hardware parameters. */

		/* Interleaved mode */
		rc=snd_pcm_hw_params_set_access(handle, params, SND_PCM_ACCESS_RW_INTERLEAVED);
		if (rc < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Error:snd_pcm_hw_params_set_access %s", snd_strerror(rc));
			term();
			return false;
		}

		/* Signed 16-bit little-endian format */
		rc=snd_pcm_hw_params_set_format(handle, params, SND_PCM_FORMAT_S16_LE);
		if (rc < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Error:snd_pcm_hw_params_set_format %s", snd_strerror(rc));
			term();
			return false;
		}

		/* Two channels (stereo) */
		rc=snd_pcm_hw_params_set_channels(handle, params, 2);
		if (rc < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Error:snd_pcm_hw_params_set_channels %s", snd_strerror(rc));
			term();
			return false;
		}

		// 44100 samples/second
		rc = snd_pcm_hw_params_set_rate(handle, params, 44100, 0);
		if (rc < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Error:snd_pcm_hw_params_set_rate %s", snd_strerror(rc));
			term();
			return false;
		}

		// Period size (512)
		period_size = std::min(SAMPLE_COUNT, (u32)config::AudioBufferSize / 4);
		rc = snd_pcm_hw_params_set_period_size_near(handle, params, &period_size, nullptr);
		if (rc < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Error:snd_pcm_hw_params_set_periods_near %s", snd_strerror(rc));
			term();
			return false;
		}
		INFO_LOG(AUDIO, "ALSA: period size set to %zd", (size_t)period_size);

		// Sample buffer size
		buffer_size = config::AudioBufferSize;
		rc = snd_pcm_hw_params_set_buffer_size_near(handle, params, &buffer_size);
		if (rc < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Error:snd_pcm_hw_params_set_buffer_size_near %s", snd_strerror(rc));
			term();
			return false;
		}
		INFO_LOG(AUDIO, "ALSA: buffer size set to %ld", buffer_size);

		/* Write the parameters to the driver */
		rc = snd_pcm_hw_params(handle, params);
		if (rc < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Unable to set hw parameters: %s", snd_strerror(rc));
			term();
			return false;
		}

		startWriter();
		return true;
	}

	bool initRecord(u32 sampling_freq) override
	{
		int err;
		if ((err = snd_pcm_open(&handle_record, "default", SND_PCM_STREAM_CAPTURE, 0)) < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Cannot open default audio capture device: %s", snd_strerror(err));
			return false;
		}
		snd_pcm_hw_params_t *hw_params;
		if ((err = snd_pcm_hw_params_malloc(&hw_params)) < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Cannot allocate hardware parameter structure: %s", snd_strerror(err));
			snd_pcm_close(handle_record);
			return false;
		}
		if ((err = snd_pcm_hw_params_any(handle_record, hw_params)) < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Cannot initialize hardware parameter structure: %s", snd_strerror(err));
			snd_pcm_hw_params_free(hw_params);
			snd_pcm_close(handle_record);
			return false;
		}
		if ((err = snd_pcm_hw_params_set_access(handle_record, hw_params, SND_PCM_ACCESS_RW_INTERLEAVED)) < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Cannot set access type: %s\n", snd_strerror(err));
			snd_pcm_hw_params_free(hw_params);
			snd_pcm_close(handle_record);
			return false;
		}
		if ((err = snd_pcm_hw_params_set_format(handle_record, hw_params, SND_PCM_FORMAT_S16_LE)) < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Cannot set sample format: %s", snd_strerror(err));
			snd_pcm_hw_params_free(hw_params);
			snd_pcm_close(handle_record);
			return false;
		}
		if ((err = snd_pcm_hw_params_set_rate(handle_record, hw_params, sampling_freq, 0)) < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Cannot set sample rate to %d Hz: %s", sampling_freq, snd_strerror(err));
			snd_pcm_hw_params_free(hw_params);
			snd_pcm_close(handle_record);
			return false;
		}
		if ((err = snd_pcm_hw_params_set_channels(handle_record, hw_params, 1)) < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Cannot set channel count: %s", snd_strerror(err));
			snd_pcm_hw_params_free(hw_params);
			snd_pcm_close(handle_record);
			return false;
		}
		if ((err = snd_pcm_hw_params(handle_record, hw_params)) < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Cannot set parameters: %s", snd_strerror(err));
			snd_pcm_hw_params_free(hw_params);
			snd_pcm_close(handle_record);
			return false;
		}
		snd_pcm_hw_params_free(hw_params);
		snd_pcm_nonblock(handle_record, 1);
		if ((err = snd_pcm_prepare(handle_record)) < 0)
		{
			ERROR_LOG(AUDIO, "ALSA: Cannot prepare device: %s", snd_strerror(err));
			snd_pcm_close(handle_record);
			return false;
		}
		INFO_LOG(AUDIO, "ALSA: Successfully initialized capture device");

		return true;
	}

	void termRecord() override
	{
		snd_pcm_close(handle_record);
	}

	u32 record(void* frame, u32 samples) override
	{
		int err = snd_pcm_readi(handle_record, frame, samples);
		if (err < (int)samples)
		{
			if (err < 0)
			{
				DEBUG_LOG(AUDIO, "ALSA: Recording error: %s", snd_strerror(err));
				err = 0;
				err = snd_pcm_prepare(handle_record);
			}
			u8 *buffer = (u8 *)frame + err;
			memset(buffer, 0, (samples - err) * 2);
		}

		return err;
	}

	~AlsaAudioBackend() override
	{
		stopWriter();
	}

	u32 push(const void* frame, u32 samples, bool wait) override
	{
		std::unique_lock<std::mutex> lock(fifoMutex);
		if (!writerRun)
			return 1;
		if (wait)
			spaceReady.wait(lock, [this, samples] { return !writerRun || fifo.size() - fifoFill >= samples; });
		if (!writerRun || fifo.size() - fifoFill < samples)
			return 1;	// stopping, or not waiting and the FIFO is full: drop this block

		const u32 *src = (const u32 *)frame;
		size_t first = std::min<size_t>(samples, fifo.size() - fifoWrite);
		memcpy(&fifo[fifoWrite], src, first * sizeof(u32));
		if (samples > first)
			memcpy(&fifo[0], src + first, (samples - first) * sizeof(u32));
		fifoWrite = (fifoWrite + samples) % fifo.size();
		fifoFill += samples;
		dataReady.notify_one();
		return 1;
	}

	void writeChunk(const u32 *data, size_t frames)
	{
		int failures = 0;
		while (frames > 0 && failures < 3)
		{
			snd_pcm_sframes_t rc = snd_pcm_writei(handle, data, frames);
			if (rc > 0)
			{
				data += rc;
				frames -= rc;
				continue;
			}
			failures++;
			if (rc == -EPIPE)
				NOTICE_LOG(AUDIO, "ALSA: underrun #%d", ++underruns);
			if (rc < 0 && snd_pcm_recover(handle, (int)rc, 1) < 0)
				std::this_thread::sleep_for(std::chrono::milliseconds(5));
		}
	}

	void writerLoop()
	{
		ThreadName _("DavCast-alsa");
		std::vector<u32> chunk(SAMPLE_COUNT);
		std::vector<float> stIn(SAMPLE_COUNT * 2);
		std::vector<float> stOut(STRETCH_OUT_FRAMES * 2);
		std::vector<s16> pcm(STRETCH_OUT_FRAMES * 2);
		const double target = (double)std::max<size_t>(buffer_size, 4 * SAMPLE_COUNT);
		double tempo = 1.0;
		double tempoSum = 0.0;
		int tempoCount = 0;
		std::unique_lock<std::mutex> lock(fifoMutex);
		while (writerRun)
		{
			// First write waits for a cushion to be banked; afterwards write whatever is available
			dataReady.wait(lock, [this] { return !writerRun || fifoFill >= (primed ? (size_t)1 : primeFrames); });
			if (!writerRun)
				break;
			primed = true;
			size_t n = std::min<size_t>(fifoFill, SAMPLE_COUNT);
			size_t first = std::min<size_t>(n, fifo.size() - fifoRead);
			memcpy(chunk.data(), &fifo[fifoRead], first * sizeof(u32));
			if (n > first)
				memcpy(chunk.data() + first, &fifo[0], (n - first) * sizeof(u32));
			fifoRead = (fifoRead + n) % fifo.size();
			fifoFill -= n;
			size_t queued = fifoFill;
			spaceReady.notify_one();
			lock.unlock();

			// Audio banked ahead of the speaker: FIFO + ALSA buffer + stretcher output
			snd_pcm_sframes_t avail = snd_pcm_avail(handle);
			size_t inAlsa = (avail >= 0 && (snd_pcm_uframes_t)avail < buffer_size) ? buffer_size - (size_t)avail : 0;
			double banked = (double)(queued + inAlsa + stretcher.numSamples());
			// When the emulator produces audio slower than it plays, stretch it (pitch unchanged) instead of running dry
			double wanted = std::min(1.0, std::max(MIN_TEMPO, banked / target));
			tempo += (wanted - tempo) * 0.1;
			stretcher.setTempo(tempo);

			const s16 *src = (const s16 *)chunk.data();
			for (size_t i = 0; i < n * 2; i++)
				stIn[i] = (float)src[i];
			stretcher.putSamples(stIn.data(), (unsigned int)n);
			unsigned int got;
			while ((got = stretcher.receiveSamples(stOut.data(), STRETCH_OUT_FRAMES)) > 0)
			{
				for (unsigned int i = 0; i < got * 2; i++)
					pcm[i] = (s16)std::clamp(stOut[i], -32768.f, 32767.f);
				writeChunk((const u32 *)pcm.data(), got);
			}

			tempoSum += tempo;
			if (++tempoCount == 430)	// about every 5 seconds
			{
				NOTICE_LOG(AUDIO, "ALSA: average tempo %.3f, underruns %d", tempoSum / tempoCount, underruns);
				tempoSum = 0.0;
				tempoCount = 0;
			}
			lock.lock();
		}
	}

	void startWriter()
	{
		size_t frames = std::max<size_t>((u32)config::AudioBufferSize, 2 * SAMPLE_COUNT);
		frames -= frames % SAMPLE_COUNT;
		{
			std::lock_guard<std::mutex> lock(fifoMutex);
			fifo.assign(frames, 0);
			fifoRead = fifoWrite = fifoFill = 0;
			primeFrames = frames / 2;
			primed = false;
			writerRun = true;
			underruns = 0;
		}
		stretcher.clear();
		stretcher.setChannels(2);
		stretcher.setSampleRate(44100);
		stretcher.setSetting(SETTING_USE_QUICKSEEK, 1);
		stretcher.setSetting(SETTING_USE_AA_FILTER, 0);
		stretcher.setTempo(1.0);
		writer = std::thread(&AlsaAudioBackend::writerLoop, this);
	}

	void stopWriter()
	{
		{
			std::lock_guard<std::mutex> lock(fifoMutex);
			writerRun = false;
		}
		dataReady.notify_all();
		spaceReady.notify_all();
		if (writer.joinable())
			writer.join();
	}

	void term() override
	{
		stopWriter();
		snd_pcm_drop(handle);
		snd_pcm_close(handle);
	}

	std::vector<std::string> getDeviceList()
	{
		std::vector<std::string> result;

		char **hints;
		int err = snd_device_name_hint(-1, "pcm", (void***)&hints);

		// Error initializing ALSA
		if (err != 0)
			return result;

		// special value to automatically detect on initialization
		result.emplace_back("auto");

		char** n = hints;
		while (*n != NULL)
		{
			// Get the type (NULL/Input/Output)
			char *type = snd_device_name_get_hint(*n, "IOID");
			char *name = snd_device_name_get_hint(*n, "NAME");

			if (name != NULL)
			{
				// We only want output or special devices (like "default" or "pulse")
				// TODO Only those with type == NULL?
				if (type == NULL || strcmp(type, "Output") == 0)
				{
					// TODO Check if device works (however we need to hash the resulting list then)
					/*snd_pcm_t *handle;
					int rc = snd_pcm_open(&handle, name, SND_PCM_STREAM_PLAYBACK, 0);

					if (rc == 0)
					{
						result.push_back(name);
						snd_pcm_close(handle);
					}
					*/

					result.emplace_back(name);
				}

			}

			if (type != NULL)
				free(type);

			if (name != NULL)
				free(name);

			n++;
		}

		snd_device_name_free_hint((void**)hints);

		return result;
	}

	Option* getOptions(int *count) override
	{
		*count = 1;
		static Option result;

		result.name = "device";
		result.caption = "Device";
		result.type = Option::list;
		result.values = getDeviceList();

		return &result;
	}
};
static AlsaAudioBackend alsaBackend;

#endif
