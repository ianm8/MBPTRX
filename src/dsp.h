#ifndef DSP_H
#define DSP_H

#include "filter.h"
#include "notch.h"
#include "util.h"

// I/Q input rate: two PCM1808 frames for every DSP sample
#define SAMPLERATE_IN (2u * SAMPLERATE)

// The receive LO is moved by IF_SHIFT (SAMPLERATE_IN / 4 = 15625 Hz) and the
// front end moves the signal back. If nothing is heard after the change,
// make this negative: it sets both the LO direction and the rotation.
#define IF_SHIFT ((int32_t)(SAMPLERATE_IN / 4u))

// ---------------------------------------------------------------------------
// Fine tuning for the fixed spectrum
//
// The receive LO stays on the spectrum centre and this oscillator moves a
// signal offset_hz from the centre to zero. offset_hz is written by core 0
// (set_frequency), tune() runs on core 1 for every sample. With offset_hz 0
// (Centre) it does nothing.
//
// The oscillator is a unit vector turned by a fixed angle every sample:
// osc_i and osc_q are cos and sin of the phase, moved on with the angle
// addition identities, so there is no table and no phase accumulator.
// ---------------------------------------------------------------------------
namespace NCO
{
  volatile static int32_t offset_hz = 0; // written by core 0
  static int32_t active_hz = 0;
  static float osc_i = 1.0f;             // oscillator vector
  static float osc_q = 0.0f;
  static float step_c = 1.0f;            // cos and sin of the phase step
  static float step_s = 0.0f;

  static void __not_in_flash_func(tune)(int32_t &i, int32_t &q)
  {
    static constexpr float OUT_MAX = 2147483520.0f; // largest float below 2^31
    const int32_t hz = offset_hz;
    if (hz != active_hz)
    {
      // only when the tuning changes
      // a signal above the centre is at a negative frequency here
      // (RF above the LO), so rotate by +hz to bring it to zero
      active_hz = hz;
      const float w = 2.0f * 3.14159265f * (float)hz / (float)SAMPLERATE;
      step_c = cosf(w);
      step_s = sinf(w);
    }
    if (hz == 0)
    {
      // Centre, nothing to do
      return;
    }

    // advance the oscillator one step
    const float ni = osc_i * step_c - osc_q * step_s;
    const float nq = osc_i * step_s + osc_q * step_c;

    // hold the amplitude at one
    const float g = 1.5f - 0.5f * (ni * ni + nq * nq);
    osc_i = ni * g;
    osc_q = nq * g;

    // rotate the sample
    const float si = (float)i;
    const float sq = (float)q;
    float ri = si * osc_i - sq * osc_q;
    float rq = si * osc_q + sq * osc_i;

    // a rotated component can reach 1.41 x full scale
    if (ri > OUT_MAX)
    {
      ri = OUT_MAX;
    }
    if (ri < -OUT_MAX)
    {
      ri = -OUT_MAX;
    }
    if (rq > OUT_MAX)
    {
      rq = OUT_MAX;
    }
    if (rq < -OUT_MAX)
    {
      rq = -OUT_MAX;
    }
    i = (int32_t)ri;
    q = (int32_t)rq;
  }
}

// ---------------------------------------------------------------------------
// CW receive filter
//
// The wanted CW signal is at -tone in the I/Q from the front end (CWL
// arrives with I and Q swapped, so it is at -tone too). The I/Q is:
//   1. moved by +tone so the CW signal is at zero
//   2. decimated by 8 to 3906.25 Hz
//   3. low-pass filtered (the bandwidth filter)
//   4. interpolated back to 31.25 kHz
//   5. moved back up to the tone, the real part is the audio
// A narrow filter at 3906 Hz takes far fewer taps than at 31.25 kHz, the
// filter is always centred on the CW tone and, being complex, it also does
// the image rejection.
//
// The bandwidth filters are soft-shouldered: a sinc (flat top) smoothed by a
// Gaussian, truncated at 4 sigma. Bandwidths are at -6 dB. The step response
// overshoots by about 1%, so they do not ring. Skirts are about as steep as
// the old 600-800 Hz filter (-60 dB at 2.5 x the -6 dB bandwidth).
//
// All taps are computed by init() at start up.
// ---------------------------------------------------------------------------
namespace CWF
{
  static constexpr uint32_t DECIMATE = 8u;
  static constexpr float FS2 = (float)SAMPLERATE / (float)DECIMATE; // 3906.25 Hz
  static constexpr float PI_F = 3.14159265f;

  // decimation and interpolation filter (31.25 kHz)
  static constexpr uint32_t DEC_TAPS = 71u;
  static constexpr uint32_t DEC_PAIRS = 36u;   // fir_sym layout, centre halved
  static constexpr uint32_t DEC_PHASE = 9u;    // taps per interpolation phase (72 / 8)
  static constexpr uint32_t DEC_LENGTH = 128u; // delay line

  // bandwidth filters (3906.25 Hz)
  // taps cover +/-4 sigma of the Gaussian, 2 / (PI * bandwidth) seconds each
  static constexpr uint32_t NUM_BW = 4u;
  static constexpr uint32_t BW_HZ[NUM_BW] = {500u, 250u, 100u, 50u};
  static constexpr uint32_t BW_TAPS[NUM_BW] = {41u, 81u, 201u, 399u};
  static constexpr uint32_t CW_PAIRS = 200u;   // (399 + 1) / 2
  static constexpr uint32_t CW_LENGTH = 512u;  // delay line

  // same level as the old filter, so the CW decoders see the same signal
  static constexpr float GAIN = 1.384f;

  static float h_dec[DEC_PAIRS];
  static float h_int[DECIMATE][DEC_PHASE];
  static float h_cw[NUM_BW][CW_PAIRS];

  static FILTER::fir_state_t<DEC_LENGTH> dec_i = {};
  static FILTER::fir_state_t<DEC_LENGTH> dec_q = {};
  static FILTER::fir_state_t<CW_LENGTH> cw_i = {};
  static FILTER::fir_state_t<CW_LENGTH> cw_q = {};
  static float hist_i[DEC_PHASE];  // bandwidth filter output, newest at [0]
  static float hist_q[DEC_PHASE];
  static uint32_t phase = 0;

  // tone oscillator
  static uint32_t active_tone = 0;
  static float osc_i = 1.0f;
  static float osc_q = 0.0f;
  static float step_c = 1.0f;
  static float step_s = 0.0f;

  static float sinc(const float x)
  {
    if (fabsf(x) < 1.0e-6f)
    {
      return 1.0f;
    }
    return sinf(PI_F * x) / (PI_F * x);
  }

  // bandwidth in Hz to filter number, 250 Hz if not found
  static uint32_t bw_index(const uint32_t hz)
  {
    for (uint32_t b=0;b<NUM_BW;b++)
    {
      if (BW_HZ[b] == hz)
      {
        return b;
      }
    }
    return 1u;
  }

  static bool valid_bandwidth(const uint32_t hz)
  {
    for (uint32_t b=0;b<NUM_BW;b++)
    {
      if (BW_HZ[b] == hz)
      {
        return true;
      }
    }
    return false;
  }

  // compute all the taps, call before core 1 starts the DSP
  static void init(void)
  {
    // decimation filter: Blackman windowed sinc, cut off at FS2 / 2
    // one extra zero tap makes 72, 9 taps for each interpolation phase
    float h[DEC_TAPS + 1u];
    float sum = 0.0f;
    const float c = (float)(DEC_TAPS - 1u) / 2.0f;
    for (uint32_t k=0;k<DEC_TAPS;k++)
    {
      const float x = (float)k - c;
      const float a = 2.0f * PI_F * (float)k / (float)(DEC_TAPS - 1u);
      const float window = 0.42f - 0.5f * cosf(a) + 0.08f * cosf(2.0f * a);
      h[k] = sinc(x / (float)DECIMATE) * window;
      sum += h[k];
    }
    h[DEC_TAPS] = 0.0f;
    for (uint32_t k=0;k<DEC_TAPS;k++)
    {
      h[k] /= sum;
    }
    for (uint32_t k=0;k<DEC_PAIRS;k++)
    {
      h_dec[k] = h[k];
    }
    h_dec[DEC_PAIRS - 1u] *= 0.5f;
    for (uint32_t p=0;p<DECIMATE;p++)
    {
      for (uint32_t j=0;j<DEC_PHASE;j++)
      {
        // zero stuffing loses a factor of DECIMATE, put it back here
        h_int[p][j] = (float)DECIMATE * h[p + DECIMATE * j];
      }
    }

    // bandwidth filters: sinc of width 0.966 x bandwidth times a Gaussian
    // of sigma 0.25 x bandwidth (in frequency), -6 dB at the bandwidth
    for (uint32_t b=0;b<NUM_BW;b++)
    {
      const uint32_t centre = (BW_TAPS[b] - 1u) / 2u;
      const float bw = (float)BW_HZ[b];
      const float width = 0.966f * bw;
      const float sigma = 2.0f / (PI_F * bw);
      float total = 0.0f;
      for (uint32_t k=0;k<CW_PAIRS;k++)
      {
        h_cw[b][k] = 0.0f;
      }
      for (uint32_t k=0;k<=centre;k++)
      {
        const float t = ((float)k - (float)centre) / FS2;
        const float g = expf(-(t * t) / (2.0f * sigma * sigma));
        h_cw[b][k] = sinc(width * t) * g;
        total += (k < centre) ? 2.0f * h_cw[b][k] : h_cw[b][k];
      }
      for (uint32_t k=0;k<=centre;k++)
      {
        h_cw[b][k] /= total;
      }
      h_cw[b][centre] *= 0.5f;
    }
  }

  // decimation filter output from the delay line
  static inline float __not_in_flash_func(decimate)(const float * a)
  {
    const float * b = a + (DEC_TAPS - 1u);
    float acc0 = 0.0f;
    float acc1 = 0.0f;
    float acc2 = 0.0f;
    float acc3 = 0.0f;
    for (uint32_t k=0;k<DEC_PAIRS;k+=4u)
    {
      acc0 += h_dec[k + 0u] * (a[0] + b[0]);
      acc1 += h_dec[k + 1u] * (a[1] + b[-1]);
      acc2 += h_dec[k + 2u] * (a[2] + b[-2]);
      acc3 += h_dec[k + 3u] * (a[3] + b[-3]);
      a += 4;
      b -= 4;
    }
    return (acc0 + acc1) + (acc2 + acc3);
  }

  // one input sample (31.25 kHz) in, one audio sample out
  static float __not_in_flash_func(process)(const float in_i, const float in_q, const uint32_t tone, const uint32_t bandwidth)
  {
    if (tone != active_tone)
    {
      // only when the CW tone changes
      active_tone = tone;
      const float w = 2.0f * PI_F * (float)tone / (float)SAMPLERATE;
      step_c = cosf(w);
      step_s = sinf(w);
    }

    // advance the oscillator, hold the amplitude at one
    const float ni = osc_i * step_c - osc_q * step_s;
    const float nq = osc_i * step_s + osc_q * step_c;
    const float g = 1.5f - 0.5f * (ni * ni + nq * nq);
    osc_i = ni * g;
    osc_q = nq * g;

    // move the CW signal from -tone to zero
    const float zi = in_i * osc_i - in_q * osc_q;
    const float zq = in_i * osc_q + in_q * osc_i;
    const float * const xi = FILTER::fir_push<DEC_LENGTH>(dec_i, zi);
    const float * const xq = FILTER::fir_push<DEC_LENGTH>(dec_q, zq);

    phase++;
    if (phase == DECIMATE)
    {
      // every 8th sample: decimate and filter
      phase = 0;
      const float di = decimate(xi);
      const float dq = decimate(xq);
      float yi = 0.0f;
      float yq = 0.0f;
      const uint32_t b = bw_index(bandwidth);
      switch (b)
      {
        case 0:
        {
          yi = FILTER::fir_sym<BW_TAPS[0], CW_LENGTH>(cw_i, di, h_cw[0]);
          yq = FILTER::fir_sym<BW_TAPS[0], CW_LENGTH>(cw_q, dq, h_cw[0]);
          break;
        }
        case 1:
        {
          yi = FILTER::fir_sym<BW_TAPS[1], CW_LENGTH>(cw_i, di, h_cw[1]);
          yq = FILTER::fir_sym<BW_TAPS[1], CW_LENGTH>(cw_q, dq, h_cw[1]);
          break;
        }
        case 2:
        {
          yi = FILTER::fir_sym<BW_TAPS[2], CW_LENGTH>(cw_i, di, h_cw[2]);
          yq = FILTER::fir_sym<BW_TAPS[2], CW_LENGTH>(cw_q, dq, h_cw[2]);
          break;
        }
        default:
        {
          yi = FILTER::fir_sym<BW_TAPS[3], CW_LENGTH>(cw_i, di, h_cw[3]);
          yq = FILTER::fir_sym<BW_TAPS[3], CW_LENGTH>(cw_q, dq, h_cw[3]);
          break;
        }
      }
      for (uint32_t j=DEC_PHASE-1u;j>0;j--)
      {
        hist_i[j] = hist_i[j - 1u];
        hist_q[j] = hist_q[j - 1u];
      }
      hist_i[0] = yi;
      hist_q[0] = yq;
    }

    // interpolate back to 31.25 kHz
    const float * const h = h_int[phase];
    float oi = 0.0f;
    float oq = 0.0f;
    for (uint32_t j=0;j<DEC_PHASE;j++)
    {
      oi += h[j] * hist_i[j];
      oq += h[j] * hist_q[j];
    }

    // back up to the tone, the real part is the audio
    return GAIN * (oi * osc_i - oq * osc_q);
  }
}

namespace DSP
{
  // --------------------------------------------------------------------------
  // 62.5 kHz I/Q front end
  //
  // The receive LO is set IF_SHIFT away from where the rest of the DSP expects
  // it, so the wanted signal is 15.6 kHz away from the analog DC offset, 1/f
  // noise and hum of the QSD and op-amps. A quarter turn per sample moves
  // everything back by SAMPLERATE_IN/4: the signal lands where it always did
  // and the analog DC lands at the band edge, -15.6 kHz, where the half-band
  // filter removes it. Every second sample is then dropped.
  //
  // In:  two 62.5 kHz frames as read from the PIO (24-bit sample in bits 31..8)
  // Out: one 31.25 kHz frame in the same format
  //
  // Quarter turn per sample, x = i + jq, n = 0, 1, 2, 3 ...
  //   IF_SHIFT > 0: x * (-j)^n,  n odd gives (q, -i) or (-q, i)
  //   IF_SHIFT < 0: x * (+j)^n,  n odd gives (-q, i) or (q, -i)
  // --------------------------------------------------------------------------
  static void __not_in_flash_func(front_end)(
    const int32_t i0,
    const int32_t q0,
    const int32_t i1,
    const int32_t q1,
    int32_t &i,
    int32_t &q)
  {
    static constexpr float ROTATE = (IF_SHIFT > 0) ? 1.0f : -1.0f;
    static constexpr float OUT_MAX = 2147483520.0f; // largest float below 2^31
    static float sign = 1.0f;

    // even sample: n = 0 or 2
    const float a0 = sign * (float)i0;
    const float b0 = sign * (float)q0;

    // odd sample: n = 1 or 3
    const float k = ROTATE * sign;
    const float a1 = k * (float)q1;
    const float b1 = -k * (float)i1;
    sign = -sign;

    float fi = 0.0f;
    float fq = 0.0f;
    FILTER::decim2_iq(a0, b0, a1, b1, fi, fq);

    if (fi > OUT_MAX)
    {
      fi = OUT_MAX;
    }
    if (fi < -OUT_MAX)
    {
      fi = -OUT_MAX;
    }
    if (fq > OUT_MAX)
    {
      fq = OUT_MAX;
    }
    if (fq < -OUT_MAX)
    {
      fq = -OUT_MAX;
    }
    i = (int32_t)fi;
    q = (int32_t)fq;
  }

  // 24-bit sample (bits 31..8) to 16 bits, rounded to nearest
  // a plain >> adds -0.5 LSB of DC, which sits on the dial frequency
  static inline int16_t __not_in_flash_func(to16)(const int32_t x)
  {
    int32_t y = (x >> 16) + ((x >> 15) & 1);
    // rounding can reach 32768 at full scale
    if (y > 32767)
    {
      y = 32767;
    }
    return (int16_t)y;
  }

  static notch_t notch;
  volatile static float agc_peak = 0.0f;

  static const int16_t __not_in_flash_func(agc)(const float in)
  {
    // limit gain to max of 100 (40db)
    static const float max_gain = 100.0f;
    // decay about 10dB per second
    static const float k = 0.99996f;

    const float magnitude = fabsf(in);
    if (magnitude>agc_peak)
    {
      agc_peak = magnitude;
    }
    else
    {
      agc_peak *= k;
    }

    // trap issues with low values
    if (agc_peak<1.0f) return (int16_t)(in * max_gain);

    // set maximum gain possible for 12 bit DAC
    const float m = 2047.0f/agc_peak;
    return (int16_t)(in*fminf(m,max_gain));
  }

  static const uint8_t __not_in_flash_func(smeter)(const uint32_t f)
  {
    // S9 = -73dBm = 141uV PP
    // need to return 10 for S9
    static constexpr float GAIN_3dB = 1.5f;
    static constexpr float GAIN_6dB = 2.0f;
    static constexpr float GAIN_9dB = 3.0f;
    static constexpr float GAIN_12dB = 4.0f;
    static constexpr float GAIN_15dB = 6.0f;
    static constexpr float GAIN_18dB = 8.0f;
    float sensitivity = 1.0f;
    if (f > 22000000ul)
    {
      sensitivity = GAIN_18dB;
    }
    else if (f > 18000000ul)
    {
      sensitivity = GAIN_12dB;
    }
    else if (f > 10000000ul && f < 11000000ul)
    {
      sensitivity = GAIN_6dB;
    }
    // add compensation gain to agc_peak
    const float comp_agc_peak = agc_peak * sensitivity;
    if (comp_agc_peak<1.0f)
    {
      return 0u;
    }
    static constexpr float S0_sig = 100.0f;
    static constexpr float S9_sig = 300.0f;
    static constexpr float S9p_sig = 8192.0f;
    static constexpr uint32_t S9_from_min = (uint32_t)(log10f(S0_sig) * 1024.0f);
    static constexpr uint32_t S9_from_max = (uint32_t)(log10f(S9_sig) * 1024.0f);
    static constexpr uint32_t S9_min = 0ul;
    static constexpr uint32_t S9_max = 10ul;
    static constexpr uint32_t S9p_from_min = (uint32_t)(log10f(S9_sig) * 1024.0f);
    static constexpr uint32_t S9p_from_max = (uint32_t)(log10f(S9p_sig) * 1024.0f);
    static constexpr uint32_t S9p_min = 11ul;
    static constexpr uint32_t S9p_max = 15ul;
    const uint32_t log_peak = (uint32_t)(log10f(comp_agc_peak) * 1024.0f);
    if (comp_agc_peak>S9_sig)
    {
      return (uint8_t)UTIL::map(log_peak,S9p_from_min,S9p_from_max,S9p_min,S9p_max);
    }
    return (uint8_t)UTIL::map(log_peak,S9_from_min,S9_from_max,S9_min,S9_max);
  }

  static void __not_in_flash_func(noise_blanker)(float &I, float &Q, const uint8_t level)
  {
    // Impulse ("pop") blanker working on the 31.25 kHz I/Q, before any
    // narrow filtering.
    //
    // Small events are blanked exactly as the original blanker did:
    // GUARD_PRE samples before + the samples over the threshold. Most
    // triggers at levels 3-5 are noise peaks and voice transients, so this
    // keeps the damage to signals the same as before.
    //
    // Big pops get more. RING_DB_PER_SAMPLE is not calibrated.
    // If big pops still click at levels 3–5, lower RING_DB_PER_SAMPLE or
    // raise GUARD_EXTRA_MAX. If the noise blanker audibly chews up
    // signals on big pops, try asymmetric guards:
    //   keep only GUARD_PRE before the pop and apply extra after it.
    //
    // Blanking only the samples over the threshold leaves that ringing, which
    // still clicks. So a pop more than BIG_POP_DB over the threshold also
    // gets 'extra' samples blanked on each side, one per 2.2 dB it rose above
    // that, enough for the ringing to decay back to the threshold:
    //
    //   GUARD_PRE + extra  |  pop  |  extra
    //
    // States:
    //   NB_IDLE    watching; average tracks the signal
    //   NB_EVENT   amplitude above threshold, peak recorded
    //   NB_POST    big pop over; waiting 'extra' samples for its trailing
    //              ringing (a new pop inside this window is merged)
    //   NB_SIGNAL  ran longer than MAX_BLANK_RUN: a real signal (voice peak,
    //              nearby station), passed untouched while the average adapts
    //
    // Delay: NB_LEN samples (64 / 31250 = ~2 ms) while enabled, none when off.

    static constexpr uint32_t NB_LEN = 64u;          // delay line, power of two
    static constexpr uint32_t NB_MASK = NB_LEN - 1u;
    static constexpr uint32_t MAX_BLANK_RUN = 32u;   // ~1 ms: longer = signal, not a pop
    static constexpr uint32_t GUARD_PRE = 2u;        // always blanked before an event (as before)
    static constexpr float BIG_POP_DB = 6.0f;        // pops this far over the threshold get extra guard
    static constexpr uint32_t GUARD_EXTRA_MAX = 12u; // extra samples each side, biggest pops (~380 us)
    static constexpr float RING_DB_PER_SAMPLE = 2.2f;// DDC FIR ringing decay (measured)
    static constexpr float alpha = 0.002f;           // average, ~16 ms at 31250 Hz
    static_assert(GUARD_PRE + 2u*GUARD_EXTRA_MAX + MAX_BLANK_RUN <= NB_LEN - 2u, "blank window must fit in the delay line");

    // thresholds, number of times greater than
    // average to trigger a blanking event
    static const float thresholds[] =
    {
      0.0f, // level 0 — unused (returns early)
      9.0f, // level 1 — only very large spikes
      7.0f, // level 2 — conservative
      5.0f, // level 3 — moderate
      3.0f, // level 4 — fairly aggressive
      2.0f  // level 5 — maximum blanking
    };

    enum nb_state_t { NB_IDLE, NB_EVENT, NB_POST, NB_SIGNAL };
    static struct
    {
      float bufI[NB_LEN];
      float bufQ[NB_LEN];
      float avg_amp;
      float peak;       // largest amplitude in the current event
      uint32_t w;       // delay line write index
      uint32_t run;     // samples in the event
      uint32_t post;    // samples since the event ended
      uint32_t extra;   // extra guard for this event, each side (0 for small pops)
      nb_state_t state;
      uint32_t active;
    } s = {};

    if ((level == 0u) || (level > 5u))
    {
      s.active = 0u;     // bypass; state and delay line refill on re-enable
      return;
    }
    const float threshold = thresholds[level];

    if (s.active == 0u)
    {
      for (uint32_t i = 0u; i < NB_LEN; i++)
      {
        s.bufI[i] = I;
        s.bufQ[i] = Q;
      }
      s.avg_amp = 0.01f;
      s.w = 0u;
      s.run = 0u;
      s.post = 0u;
      s.state = NB_IDLE;
      s.active = 1u;
    }

    // wideband instantaneous amplitude (fast L1 estimate)
    const float amp = fabsf(I) + fabsf(Q);
    const float on  = threshold * s.avg_amp;   // event while above this

    // replace the last 'gap' stored samples by a straight line from the
    // last good sample before them to the current (good) sample
    auto blank = [&](const uint32_t gap)
    {
      const uint32_t ia = (s.w - gap - 1u) & NB_MASK;  // last good sample
      const float aI = s.bufI[ia];
      const float aQ = s.bufQ[ia];
      const float stepI = (I - aI) / (float)(gap + 1u);
      const float stepQ = (Q - aQ) / (float)(gap + 1u);
      for (uint32_t p = 1u; p <= gap; p++)
      {
        const uint32_t idx = (s.w - (gap + 1u - p)) & NB_MASK;
        s.bufI[idx] = aI + stepI * (float)p;
        s.bufQ[idx] = aQ + stepQ * (float)p;
      }
    };

    switch (s.state)
    {
      case NB_IDLE:
      {
        if (amp > on)
        {
          s.state = NB_EVENT;
          s.run = 1u;
          s.peak = amp;
        }
        else
        {
          s.avg_amp += alpha * (amp - s.avg_amp);
        }
        break;
      }
      case NB_EVENT:
      {
        if (amp > on)
        {
          if (amp > s.peak) s.peak = amp;
          if (++s.run > MAX_BLANK_RUN)
          {
            s.state = NB_SIGNAL;             // too long for a pop
          }
        }
        else
        {
          // pop over. A pop only just over the threshold (a noise peak or
          // voice transient, most false triggers) is blanked exactly as
          // before: GUARD_PRE + the samples over the threshold. A pop well
          // over the threshold also gets 'extra' samples on BOTH sides, enough
          // for its ringing to decay back down to the threshold.
          const float over_db = 20.0f * log10f(s.peak / on);
          uint32_t extra = 0u;
          if (over_db > BIG_POP_DB)
          {
            extra = (uint32_t)((over_db - BIG_POP_DB) / RING_DB_PER_SAMPLE) + 1u;
            if (extra > GUARD_EXTRA_MAX) extra = GUARD_EXTRA_MAX;
          }
          if (extra == 0u)
          {
            blank(GUARD_PRE + s.run);        // this sample is clean: blank now
            s.avg_amp += alpha * (amp - s.avg_amp);
            s.state = NB_IDLE;
          }
          else
          {
            s.extra = extra;
            s.post = 1u;                     // this sample is the first trailing one
            s.state = NB_POST;
          }
        }
        break;
      }
      case NB_POST:
      {
        if (amp > on)
        {
          if (s.run + s.post + 1u <= MAX_BLANK_RUN)
          {
            // another pop inside the trailing guard: merge it
            s.run += s.post + 1u;
            s.post = 0u;
            if (amp > s.peak) s.peak = amp;
            s.state = NB_EVENT;
          }
          else
          {
            s.state = NB_SIGNAL;             // a dense train: treat as signal
          }
        }
        else if (s.post < s.extra)
        {
          s.post++;                          // still inside the trailing guard
        }
        else
        {
          // this sample is clean: blank pre-guard + pop + trailing guard
          blank(GUARD_PRE + s.extra + s.run + s.post);
          s.avg_amp += alpha * (amp - s.avg_amp);
          s.state = NB_IDLE;
        }
        break;
      }
      case NB_SIGNAL:
      {
        s.avg_amp += alpha * (amp - s.avg_amp);   // follow the signal
        if (amp <= on)
        {
          s.state = NB_IDLE;
        }
        break;
      }
    }

    // delay line: emit the sample from NB_LEN calls ago, store the current one
    const float outI = s.bufI[s.w];
    const float outQ = s.bufQ[s.w];
    s.bufI[s.w] = I;
    s.bufQ[s.w] = Q;
    s.w = (s.w + 1u) & NB_MASK;
    I = outI;
    Q = outQ;
  }

  static const int16_t __not_in_flash_func(process_ssb)(
    const int16_t in_i,
    const int16_t in_q,
    const uint32_t jnr_level,
    const uint8_t bw,
    const uint8_t nb_level)
  {
    // remove DC
    float ii = FILTER::dc1f((float)in_i / 32768.0f);
    float qq = FILTER::dc2f((float)in_q / 32768.0f);

    // noise blanker
    noise_blanker(ii,qq,nb_level);

    // phase shift IQ +/- 45
    const float p45 = FILTER::fap1f(ii);
    const float n45 = FILTER::fap2f(qq);

    // reject image
    const float ssb = p45 - n45;

    // LPF
    const float audio_lpf = FILTER::bwf[bw](ssb);

    // HPF
    const float audio_raw = FILTER::hpf_200f(audio_lpf);

    // notch
    const float audio_notch = notch.process(audio_raw);

    // JNR
    const float audio_out = FILTER::jnr(audio_notch,jnr_level);

    // AGC returns 12 bit value
    return agc(audio_out * 32768.0f);
  }

  static const int16_t __not_in_flash_func(process_dig)(const int16_t in_i,const int16_t in_q)
  {
    // remove DC
    const float ii = FILTER::dc1f((float)in_i / 32768.0f);
    const float qq = FILTER::dc2f((float)in_q / 32768.0f);

    // phase shift IQ +/- 45
    const float p45 = FILTER::fap1f(ii);
    const float n45 = FILTER::fap2f(qq);

    // reject image
    const float ssb = p45 - n45;

    // LPF
    const float audio_out = FILTER::lpf_3000f_rx(ssb);

    // AGC returns 12 bit value
    return agc(audio_out * 32768.0f);
  }

  static const int16_t __not_in_flash_func(process_ft8)(const int16_t in_i,const int16_t in_q,float &ft8_audio)
  {
    // remove DC
    const float ii = FILTER::dc1f((float)in_i / 32768.0f);
    const float qq = FILTER::dc2f((float)in_q / 32768.0f);

    // phase shift IQ +/- 45
    const float p45 = FILTER::fap1f(ii);
    const float n45 = FILTER::fap2f(qq);

    // reject image
    const float ssb = p45 - n45;

    // LPF
    ft8_audio = FILTER::lpf_3000f_rx(ssb);

    // AGC for audio monitoring and s-meter
    return agc(ft8_audio * 32768.0f);
  }

  static const int16_t __not_in_flash_func(process_cw)(
    const int16_t in_i,
    const int16_t in_q,
    const uint32_t tone,
    const uint32_t bandwidth,
    float &sig)
  {
    // remove DC
    const float ii = FILTER::dc1f((float)in_i / 32768.0f);
    const float qq = FILTER::dc2f((float)in_q / 32768.0f);

    // CW filter centred on the tone, also rejects the image (see CWF)
    sig = CWF::process(ii, qq, tone, bandwidth);

    // AGC returns 12 bit value
    return agc(sig * 32768.0f);
  }

  static const int16_t __not_in_flash_func(process_am)(const int16_t in_i, const int16_t in_q, const uint32_t jnr_level)
  {
    // AM envelope detector at zero IF with carrier-referenced AGC.
    // The LO is on the dial frequency, so the carrier is at zero. There is no
    // DC block before the detector: the 62.5 kHz front end has already moved
    // the analog DC offset to -15.6 kHz, outside the channel filter.
    // The DC component of the envelope IS the carrier level A, so a slow
    // LPF of the envelope gives a gain reference that ignores modulation
    // entirely - no syllabic pumping - while still tracking QSB.

    // AGC settings
    static constexpr float max_gain = 100.0f;

    // one-pole corner ~ alpha*fs/(2*pi)
    // = ~5 Hz at fs = 31.25 kHz;
    // scale for your RX sample rate
    static constexpr float agc_alpha = 0.001f;

    // DAC amplitude at m = 1.0; leaves
    // ~+28% positive-peak headroom
    // below the 12-bit limit of 2047
    static constexpr float target = 1600.0f;

    // carrier level
    volatile static float agc_carrier = 0.0f;

    // channel filter, pre-detection: two instances of the SAME design
    // (identical coefficients, separate state per instance)
    const float ii = FILTER::lpf_fs8f_rx1((float)in_i / 32768.0f);
    const float qq = FILTER::lpf_fs8f_rx2((float)in_q / 32768.0f);

    // exact envelope at zero IF (single VSQRT.F32 on the RP2350 FPU)
    const float envelope = sqrtf(ii * ii + qq * qq);

    // carrier tracker: slow one-pole LPF of the envelope. The fmaxf
    // floor at envelope/2 is a fast-attack guard: a strong signal
    // appearing suddenly is caught to within 6 dB immediately instead
    // of blasting through for the LPF settling time. For m <= 1 the
    // floor never exceeds the true carrier, so it cannot cause pumping;
    // the slow tracker then converges the last few dB smoothly.
    const float agc_envelope = envelope * 32768.0f;
    agc_carrier += (agc_envelope - agc_carrier) * agc_alpha;
    if (agc_envelope > 4.0f * agc_carrier)
    {
      agc_carrier = agc_envelope * 0.5f;
    }
    agc_peak = agc_carrier * 4.0f;

    // gain from carrier level: m = 1.0 maps to 'target' at the DAC
    float gain = max_gain;
    if (agc_carrier > 1.0f)
    {
      gain = target / agc_carrier;
    }
    gain = fminf(gain, max_gain);

    // carrier removal, audio shaping, noise reduction as before
    const float audio_raw = FILTER::lpf_3000f(FILTER::dcf(envelope));
    const float audio_out = FILTER::jnr(audio_raw, jnr_level);
    return (int16_t)(audio_out * 32768.0f * gain);
  }

  static const uint32_t __not_in_flash_func(get_mic_peak_level)(const int16_t mic_in)
  {
    static const uint32_t MIC_LEVEL_DECAY_RATE = 50ul;
    static const uint32_t MIC_LEVEL_HANG_TIME = 500ul;
    static uint32_t mic_peak_level = 0;
    static uint32_t mic_level_update = 0;
    static uint32_t mic_hangtime_update = 0;
    const uint32_t now = millis();
    const uint32_t mic_level = abs(mic_in)>>5;
    if (mic_level>mic_peak_level)
    {
      mic_peak_level = mic_level;
      mic_level_update = now + MIC_LEVEL_DECAY_RATE;
      mic_hangtime_update = now + MIC_LEVEL_HANG_TIME;
    }
    else
    {
      if (now>mic_hangtime_update)
      {
        if (now>mic_level_update)
        {
          if (mic_peak_level) mic_peak_level--;
          mic_level_update = now + MIC_LEVEL_DECAY_RATE;
        }
      }
    }
    return mic_peak_level;
  }

  static float __not_in_flash_func(mic_process)(const float sample, const uint8_t level)
  {
    // use tanh for soft clipping

    if (level == 0) return sample;
    if (level > 5) return sample;

    // drive values mapped to processing levels 1–5
    // level 0 = bypass (filter state is left untouched)
    static const float DRIVE_TABLE[6] =
    {
      0.0f,   // 0 — bypass
      1.5f,   // 1 — subtle warmth
      3.0f,   // 2 — light SSB processing
      5.0f,   // 3 — typical SSB (good starting point)
      7.5f,   // 4 — aggressive
      12.0f,  // 5 — contest/heavy
    };
  
    const float drive = DRIVE_TABLE[level];
    const float clipped = tanhf(sample * drive) / tanhf(drive);
    return clipped;
  }

  static void __not_in_flash_func(cessb)(float& ii, float& qq)
  {
    ii *= 1.5f;
    qq *= 1.5f;
    const float mag_raw = sqrtf(ii*ii + qq*qq);
    const float mag_max = fmaxf(mag_raw, 1.0f);
    ii = FILTER::lpf_2600if_tx(ii / mag_max);
    qq = FILTER::lpf_2600qf_tx(qq / mag_max);
  }

  static const void __not_in_flash_func(process_mic)(
    const int16_t s,
    int16_t &out_i,
    int16_t &out_q,
    const float mic_gain,
    const uint8_t proc_level,
    const bool cessb_on)
  {
    // input is 12 bits
    // convert to float
    // remove Mic DC
    // mic processing
    // 2400 LPF 
    // phase shift I
    // phase shift Q
    // convert to int
    // output is 10 bits
    const float ac_sig = FILTER::dcf(((float)s)*(1.0f/2048.0f)) * mic_gain;
    const float mic_proc = mic_process(ac_sig,proc_level);
    const float mic_sig = FILTER::lpf_2600f_tx(mic_proc);
    float ii = FILTER::fap1f(mic_sig);
    float qq = FILTER::fap2f(mic_sig);
    if (cessb_on) cessb(ii,qq);
    out_i = (int16_t)(ii * 512.0f);
    out_q = (int16_t)(qq * 512.0f);
  }

  static const void __not_in_flash_func(process_dig)(const int16_t s,int16_t &out_i,int16_t &out_q)
  {
    // input is 12 bits
    // convert to float
    // remove DC
    // 3000 Hz LPF 
    // phase shift I
    // phase shift Q
    // convert to int
    // output is 10 bits
    const float ac_sig = FILTER::dcf(((float)s)*(1.0f/2048.0f));
    const float lp_sig = FILTER::lpf_3000f_tx(ac_sig);
    float ii = FILTER::fap1f(lp_sig);
    float qq = FILTER::fap2f(lp_sig);
    out_i = (int16_t)(ii * 512.0f);
    out_q = (int16_t)(qq * 512.0f);
  }
}

#endif