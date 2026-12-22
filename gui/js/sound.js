// Propeller, motor and airflow, synthesised from RPM and airspeed. No samples.

const SPEED_OF_SOUND = 340;
const PROP_BLADES = 2;

export class Sound {
  constructor() {
    this.on = false;
  }

  // Browsers only allow sound after a click or key press, so this is called from one.
  async toggle() {
    if (!this.context) this.build();
    this.on = !this.on;
    if (this.on) await this.context.resume();
    this.master.gain.setTargetAtTime(this.on ? 0.5 : 0, this.context.currentTime, 0.05);
    return this.on;
  }

  build() {
    const ctx = this.context = new AudioContext();
    this.master = new GainNode(ctx, { gain: 0 });
    const limiter = new DynamicsCompressorNode(ctx, { threshold: -12, ratio: 12 });
    this.master.connect(limiter).connect(ctx.destination);

    // Blade passing frequency with its harmonics, duller at low throttle.
    this.propFilter = new BiquadFilterNode(ctx, { type: "lowpass", frequency: 400 });
    this.propGain = new GainNode(ctx, { gain: 0 });
    this.prop = new OscillatorNode(ctx, { type: "sawtooth", frequency: 20 });
    // The blades are never quite equal, which adds the once-per-turn growl.
    this.turn = new OscillatorNode(ctx, { type: "triangle", frequency: 10 });
    const turnGain = new GainNode(ctx, { gain: 0.5 });
    this.prop.connect(this.propFilter);
    this.turn.connect(turnGain).connect(this.propFilter);
    this.propFilter.connect(this.propGain).connect(this.master);

    // Motor and ESC whine.
    this.whine = new OscillatorNode(ctx, { type: "triangle", frequency: 200 });
    this.whineGain = new GainNode(ctx, { gain: 0 });
    this.whine.connect(this.whineGain).connect(this.master);

    // Air over the airframe and prop wash: filtered noise.
    const noise = ctx.createBuffer(1, ctx.sampleRate * 2, ctx.sampleRate);
    const data = noise.getChannelData(0);
    for (let i = 0; i < data.length; i++) data[i] = Math.random() * 2 - 1;
    this.air = new AudioBufferSourceNode(ctx, { buffer: noise, loop: true });
    this.airFilter = new BiquadFilterNode(ctx, { type: "bandpass", frequency: 500, Q: 0.6 });
    this.airGain = new GainNode(ctx, { gain: 0 });
    this.air.connect(this.airFilter).connect(this.airGain).connect(this.master);

    for (const source of [this.prop, this.turn, this.whine, this.air]) source.start();
  }

  // closing: speed towards the listener, m/s.
  update({ rpm, rpmRef, airspeed, distance, closing }) {
    if (!this.on) return;
    const at = this.context.currentTime;
    const set = (param, value) => param.setTargetAtTime(value, at, 0.03);
    const doppler = SPEED_OF_SOUND / (SPEED_OF_SOUND - Math.max(-100, Math.min(100, closing)));
    const near = 1 / (1 + distance / 12);
    const load = Math.min(1.3, rpm / rpmRef);
    const turnHz = rpm / 60 * doppler;

    set(this.prop.frequency, Math.max(1, turnHz * PROP_BLADES));
    set(this.turn.frequency, Math.max(1, turnHz));
    set(this.propFilter.frequency, (250 + 2200 * load) * (0.35 + 0.65 * near));
    set(this.propGain.gain, 0.9 * load ** 1.5 * near);
    set(this.whine.frequency, Math.max(1, turnHz * 7));
    set(this.whineGain.gain, 0.05 * Math.min(1, load * 3) * near * near);
    set(this.airFilter.frequency, 250 + 22 * airspeed * doppler);
    set(this.airGain.gain, (0.25 * Math.min(1.5, airspeed / 30) ** 2 + 0.2 * load ** 2) * near);
  }
}
