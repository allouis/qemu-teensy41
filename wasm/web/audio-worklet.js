// Plays 16-bit PCM from a single-producer ring in the emulator's shared memory.
const HEADER = 16, SIZE = 1 << 18, MASK = SIZE - 1;

class RingPlayer extends AudioWorkletProcessor {
    constructor(options) {
        super();
        const { memory, ptr } = options.processorOptions;
        this.u32 = new Uint32Array(memory, ptr, 4);
        this.data = new Uint8Array(memory, ptr + HEADER, SIZE);
        this.started = false;
    }

    process(inputs, outputs) {
        const out = outputs[0], frames = out[0].length;
        const ch = this.u32[3] || 2, bytes = 2 * ch;
        const wr = Atomics.load(this.u32, 0);
        let rd = this.u32[1];
        let avail = ((wr - rd) >>> 0) / bytes | 0;
        const target = sampleRate * 0.04 | 0;       // 40 ms of cushion

        if (!this.started) {
            if (avail < target) return true;        // wait for the cushion
            this.started = true;
        }
        if (avail > target * 4) {                   // fell behind: skip ahead
            rd = (rd + (avail - target) * bytes) >>> 0;
            avail = target;
        }
        if (avail < frames) {                       // underrun: rebuild cushion
            this.started = false;
            Atomics.store(this.u32, 1, rd);
            return true;
        }
        const d = this.data;
        for (let i = 0; i < frames; i++) {
            for (let c = 0; c < out.length; c++) {
                const o = (rd + 2 * Math.min(c, ch - 1)) & MASK;
                const v = d[o] | d[(o + 1) & MASK] << 8;
                out[c][i] = (v << 16 >> 16) / 32768;
            }
            rd = (rd + bytes) >>> 0;
        }
        Atomics.store(this.u32, 1, rd);
        return true;
    }
}
registerProcessor('ring-player', RingPlayer);
