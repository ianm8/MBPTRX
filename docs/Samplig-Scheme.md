# 62.5 KHz -> 31250 Hz Downsample Method

**1. Analog I/Q into the PCM1808 at 62.5 kHz.**
- In receive the LO is set 15.625 kHz above the dial (`IF_SHIFT`), so analog DC (the LO) is at +15.625 kHz.
- Complex sampling at 62.5 kHz captures the LO ±31.25 kHz. In dial terms that is −15.6 kHz to +46.9 kHz.
- The wanted band, dial ±15.6 kHz, is everything between 15.6 and 31.25 kHz below the LO. The band above the LO is thrown away in step 3.
- The left edge of the display is about 30 kHz from the LO, where the two analog RC low-pass filters have rolled off by roughly 5–6 dB. That's the tilt `analog_eq` corrects.

**2. Multiply by (−j)ⁿ, a shift of fs/4.**
- Multiplying by (−j)ⁿ moves everything by 15.625 kHz. The dial becomes digital 0 Hz and the window is now ±31.25 kHz around it.
- Analog DC moves with everything else, to **+15.625 kHz**.
- The part of the band above the LO that was between +31.25 and +46.9 kHz wraps round to −31.25 to −15.6 kHz.
- The wanted ±15.6 kHz is now centred and ready for the half-band filter.

**3. Half-band filter, then keep every second sample: 31.25 kHz.**
- The filter is flat over ±14 kHz (0.002 dB ripple), −6 dB at ±15.625 kHz and below −72 dB beyond ±17.25 kHz.
- Keeping every second sample gives a 31.25 kHz rate, so the window is ±15.625 kHz.
- Anything between 15.6 and 31.25 kHz folds back in, shown by the orange dashed curve. Inside ±14 kHz the folded-in signals are more than 72 dB down.
- Only the outer 14–15.6 kHz on each side holds the filter edge plus some folded-in signal.
- **Analog DC now sits exactly on the new Nyquist frequency, ±15.625 kHz**, at the half-band's −6 dB point. Being on Nyquist, it is the same point at both edges.

**4. The display.**
- The 1024-point FFT at 31.25 kHz gives 30.52 Hz bins. Each pixel takes the highest of 4 bins, so it covers 122.07 Hz.
- The 240 pixels use bins 33–992. That spans **−14.65 to +14.65 kHz**, labelled ±14 kHz.
- The dial (or the Fixed-mode centre) falls between pixels 119 and 120.
- Analog DC at +15.625 kHz is just **0.94 kHz past the right edge**. So the right side of the display is analog 0.94–3 kHz from the LO, which is why close-in noise near the LO, the 10 m clutter, shows there first.
