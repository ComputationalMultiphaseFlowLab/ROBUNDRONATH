// the microphone trial: passes the sound on as 16-bit samples (nothing is kept)
registerProcessor('mic', class extends AudioWorkletProcessor {
  constructor() { super(); this.a = new Int16Array(2048); this.n = 0; }
  process(inputs) {
    const c = inputs[0][0];
    if (c) for (const v of c) {
      this.a[this.n++] = Math.max(-1, Math.min(1, v)) * 32767;
      if (this.n === this.a.length) { this.port.postMessage(this.a.slice().buffer); this.n = 0; }
    }
    return true;
  }
});
