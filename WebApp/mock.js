// Practice robot: open the app with ?mock=1 to try every control without
// the real robot. Byte-level emulation of the Nano's packet handlers.
import { buildPacket, PacketParser, T } from "./protocol.js";

export function connectMock(events = {}) {
  const parser = new PacketParser();
  const state = {
    mode: 1, boot: 1, drive: [1, 0], pitch: 0, roll: 0,
    trot: { cycle_ms: 440, lift_deg: 30, fwd_deg: 22, back_deg: 14, duty: 0.56 },
    crawl: { cycle_ms: 1400, lift_deg: 25, fwd_deg: 16, back_deg: 12, duty: 0.8 },
    kind: 0,
  };
  let dataCb = () => {};
  const reply = (type, payload) => {
    const pkt = buildPacket(type, payload);
    // Deliver in 20-byte notifications after a short "radio" delay.
    setTimeout(() => { for (let i = 0; i < pkt.length; i += 20) dataCb(pkt.slice(i, i + 20)); }, 25);
  };
  const ack = (t) => reply(T.ACK, Uint8Array.of(t, 0));
  const f32 = (dv, o) => dv.getFloat32(o, true);

  function handle({ type, payload }) {
    const dv = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
    switch (type) {
      case T.PING: reply(T.PONG, new Uint8Array(0)); break;
      case T.SET_MODE: {
        state.mode = payload[0] === 6 ? 1 : payload[0];
        // Actions finish by themselves (Sit holds).
        if (payload[0] >= 10 && payload[0] !== 13) {
          const m = state.mode;
          setTimeout(() => { if (state.mode === m) state.mode = 1; }, 4000);
        }
        ack(type); break;
      }
      case T.SET_GAIT:
        if (payload[0] !== state.kind && state.mode >= 7) { reply(T.ACK, Uint8Array.of(type, 3)); break; }
        state.kind = payload[0]; ack(type); break;
      case T.GET_GAIT: reply(T.GAIT, Uint8Array.of(state.kind)); break;
      case T.SET_DRIVE: state.drive = [f32(dv, 0), f32(dv, 4)]; ack(type); break;
      case T.SET_BOOT: state.boot = payload[0]; ack(type); break;
      case T.GET_BOOT: reply(T.BOOT, Uint8Array.of(state.boot, 2)); break;
      case T.SET_TROT:
        state[state.kind ? "crawl" : "trot"] = { cycle_ms: dv.getUint16(0, true), lift_deg: f32(dv, 2), fwd_deg: f32(dv, 6),
          back_deg: f32(dv, 10), duty: f32(dv, 14) };
        ack(type); break;
      case T.GET_TROT: {
        const b = new DataView(new ArrayBuffer(18)); const p = state.kind ? state.crawl : state.trot;
        b.setUint16(0, p.cycle_ms, true); b.setFloat32(2, p.lift_deg, true); b.setFloat32(6, p.fwd_deg, true);
        b.setFloat32(10, p.back_deg, true); b.setFloat32(14, p.duty, true);
        reply(T.TROT, new Uint8Array(b.buffer)); break;
      }
      case T.STATUS_REQ: {
        const b = new DataView(new ArrayBuffer(49));
        const t = Date.now() / 1000;
        b.setUint8(0, state.mode);
        b.setFloat32(17, 1.2 * Math.sin(t), true); b.setFloat32(21, 0.8 * Math.cos(t * 0.7), true);
        reply(T.STATUS, new Uint8Array(b.buffer)); break;
      }
    }
  }

  return Promise.resolve({
    name: "Practice robot",
    state,
    async write(bytes) {
      await new Promise((r) => setTimeout(r, 10));
      for (const pkt of parser.feed(bytes)) handle(pkt);
    },
    onData(cb) { dataCb = cb; },
    close() { events.lost && events.lost(); },
    // Practice the auto-reconnect: link.simulateDrop() in the console.
    simulateDrop() {
      events.reconnecting && events.reconnecting(1, 6);
      setTimeout(() => events.reconnected && events.reconnected(), 900);
    },
  });
}
