// Runs the Teensy 4.1 emulator (QEMU compiled to WebAssembly) in the page and
// connects its USB serial port and USB audio stream.
const HEADER = 16, SIZE = 1 << 18, MASK = SIZE - 1;

export class Emulator {
    // opts: { firmware: Uint8Array, firmwareName, sd: Uint8Array|null,
    //         onSerial(bytes), onLog(line), extraArgs: [] }
    static async start(opts) {
        const e = new Emulator();
        const { default: init } = await import('./qemu-system-aarch64');
        const fw = '/firmware' + (/\.(hex|elf|bin)$/i.exec(opts.firmwareName || '') || ['.hex'])[0];
        const args = ['-M', 'teensy41', '-kernel', fw, '-display', 'none',
                      '-monitor', 'none', '-serial', 'null'];
        if (opts.sd) args.push('-drive', 'if=sd,format=raw,file=/sd.img');
        args.push(...(opts.extraArgs || []));
        const log = opts.onLog || (() => {});
        e.module = await init({
            arguments: args,
            preRun: [(m) => {
                m.FS.writeFile(fw, opts.firmware);
                if (opts.sd) m.FS.writeFile('/sd.img', opts.sd);
            }],
            print: log, printErr: log,
            locateFile: (f) => new URL(f, import.meta.url).href,
            mainScriptUrlOrBlob: new URL('./qemu-system-aarch64', import.meta.url).href,
        });
        const m = e.module;
        e.memory = (m.wasmMemory || m.HEAPU8).buffer || m.HEAPU8.buffer;
        const ring = (i) => {
            const ptr = Number(m._imxrt_web_ring(i));
            return { ptr, u32: new Uint32Array(e.memory, ptr, 4),
                     data: new Uint8Array(e.memory, ptr + HEADER, SIZE) };
        };
        e.tx = ring(0); e.rx = ring(1); e.pcm = ring(2);
        e.timer = setInterval(() => {
            const r = e.tx, wr = Atomics.load(r.u32, 0);
            let rd = r.u32[1];
            const n = (wr - rd) >>> 0;
            if (!n) return;
            const out = new Uint8Array(n);
            for (let i = 0; i < n; i++) out[i] = r.data[(rd + i) & MASK];
            Atomics.store(r.u32, 1, wr);
            opts.onSerial(out);
        }, 8);
        return e;
    }

    // Send bytes to the device's USB serial port.
    write(bytes) {
        const r = this.rx, wr = r.u32[0];
        for (let i = 0; i < bytes.length; i++) r.data[(wr + i) & MASK] = bytes[i];
        Atomics.store(r.u32, 0, (wr + bytes.length) >>> 0);
    }

    // Start playing the device's USB audio. Call from a user gesture.
    async startAudio() {
        const ctx = this.audio = new AudioContext({ sampleRate: 44100, latencyHint: 'interactive' });
        await ctx.audioWorklet.addModule(new URL('./audio-worklet.js', import.meta.url));
        const node = new AudioWorkletNode(ctx, 'ring-player', {
            numberOfInputs: 0, outputChannelCount: [2],
            processorOptions: { memory: this.memory, ptr: this.pcm.ptr },
        });
        node.connect(ctx.destination);
        await ctx.resume();
    }

    // The current contents of the SD card image.
    readSd() {
        return this.module.FS.readFile('/sd.img');
    }
}
