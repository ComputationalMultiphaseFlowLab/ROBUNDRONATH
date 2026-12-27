// the microphone, while "Hold to talk" is held: 16 kHz 16-bit samples for the Mac (nothing is kept)
registerProcessor('mic', class extends AudioWorkletProcessor {
  constructor() { super(); this.a = new Int16Array(1024); this.n = 0; this.sum = 0; this.k = 0; this.t = 0; }
  process(inputs) {
    const c = inputs[0][0], step = sampleRate / 16000;
    if (c) for (const v of c) {   // each new sample: the mean of the ones it replaces
      this.sum += v; this.k++; this.t++;
      if (this.t < step) continue;
      this.t -= step;
      this.a[this.n++] = Math.max(-1, Math.min(1, this.sum / this.k)) * 32767;
      this.sum = this.k = 0;
      if (this.n === this.a.length) { this.port.postMessage(this.a.slice().buffer); this.n = 0; }
    }
    return true;
  }
});
