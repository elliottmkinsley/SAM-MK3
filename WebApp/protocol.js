// Automoton robot protocol over Web Bluetooth.
//
// Same 0xBC packets as the USB cable / Walk Studio (see
// firmware/Nano/nano_demo/nano_demo.ino). The Nano exposes a Nordic-UART
// style service: we write bytes to RX, replies arrive as notifications
// on TX. Both directions are a byte stream in <= 20-byte chunks.

export const UART_SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
export const UART_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"; // phone -> robot
export const UART_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"; // robot -> phone

const MARKER = 0xbc;
export const T = {
  PING: 0x01, PONG: 0x02, SET_MODE: 0x12, STATUS_REQ: 0x13, STATUS: 0x14,
  SET_TROT: 0x30, GET_TROT: 0x31, TROT: 0x32, SET_DRIVE: 0x33,
  SET_BOOT: 0x34, GET_BOOT: 0x35, BOOT: 0x36, SET_GAIT: 0x37, GET_GAIT: 0x38, GAIT: 0x39, ACK: 0x7e,
};
export const MODE = {
  HOME: 0, STAND: 1, AUTO_FOLLOW: 6, FAST_TROT: 7, DEMO_SEEK: 8, DEMO_TRICKS: 9,
  SPIN_CW: 10, SPIN_CCW: 11, SHAKE: 12, SIT: 13, SEARCH: 14, BALANCE: 15,
};
export const MODE_NAMES = {
  0: "Home", 1: "Standing", 2: "Saved loop", 3: "Saved right", 4: "Saved left",
  5: "Desktop stream", 6: "Tracking", 7: "Walk mode", 8: "Demo 1 · Seek", 9: "Demo 2 · Tricks",
  10: "Spinning ↻", 11: "Spinning ↺", 12: "Shake", 13: "Sitting", 14: "Quick search", 15: "Balancing",
};
const ACK_TEXT = { 1: "bad length", 2: "bad value", 3: "bad mode" };

export function buildPacket(type, payload = new Uint8Array(0)) {
  const out = new Uint8Array(4 + payload.length);
  out[0] = MARKER; out[1] = type; out[2] = payload.length;
  out.set(payload, 3);
  let sum = type + payload.length;
  for (const b of payload) sum += b;
  out[3 + payload.length] = sum & 0xff;
  return out;
}

/** Streaming parser: feed bytes, get complete {type, payload} packets. */
export class PacketParser {
  constructor() { this.buf = []; }
  feed(bytes) {
    const out = [];
    for (const b of bytes) this.buf.push(b);
    for (;;) {
      const i = this.buf.indexOf(MARKER);
      if (i < 0) { this.buf.length = 0; break; }
      if (i > 0) this.buf.splice(0, i);
      if (this.buf.length < 4) break;
      const type = this.buf[1], len = this.buf[2];
      if (this.buf.length < 4 + len) break;
      const payload = Uint8Array.from(this.buf.slice(3, 3 + len));
      let sum = type + len;
      for (const b of payload) sum += b;
      if ((sum & 0xff) === this.buf[3 + len]) {
        out.push({ type, payload });
        this.buf.splice(0, 4 + len);
      } else {
        this.buf.splice(0, 1);   // bad checksum: resync on next marker
      }
    }
    return out;
  }
}

/**
 * Robot client. `link` must provide: write(Uint8Array) -> Promise,
 * onData(cb(Uint8Array)), and optionally close().
 * One request at a time (requests are queued) so replies never mix.
 */
export class Robot {
  constructor(link) {
    this.link = link;
    this.parser = new PacketParser();
    this.waiter = null;
    this.queue = Promise.resolve();
    link.onData((bytes) => {
      for (const pkt of this.parser.feed(bytes)) {
        if (this.waiter && this.waiter.types.includes(pkt.type)) {
          const w = this.waiter; this.waiter = null; clearTimeout(w.timer); w.resolve(pkt);
        }
      }
    });
  }

  _exchange(type, payload, replyTypes, timeoutMs = 1500) {
    const run = async () => {
      const reply = new Promise((resolve, reject) => {
        const timer = setTimeout(() => { this.waiter = null; reject(new Error("robot didn't answer")); }, timeoutMs);
        this.waiter = { types: replyTypes, resolve, timer };
      });
      await this.link.write(buildPacket(type, payload));
      return reply;
    };
    const p = this.queue.then(run, run);
    this.queue = p.catch(() => {});
    return p;
  }

  async _ack(type, payload) {
    const pkt = await this._exchange(type, payload, [T.ACK]);
    if (pkt.payload[0] !== type) throw new Error("unexpected reply");
    if (pkt.payload[1] !== 0) throw new Error("robot rejected it (" + (ACK_TEXT[pkt.payload[1]] || pkt.payload[1]) + ")");
    return true;
  }

  ping() { return this._exchange(T.PING, new Uint8Array(0), [T.PONG], 3000); }
  setMode(mode) { return this._ack(T.SET_MODE, Uint8Array.of(mode)); }
  setBoot(program) { return this._ack(T.SET_BOOT, Uint8Array.of(program)); }

  setDrive(speed, turn) {
    const b = new DataView(new ArrayBuffer(8));
    b.setFloat32(0, speed, true); b.setFloat32(4, turn, true);
    return this._ack(T.SET_DRIVE, new Uint8Array(b.buffer));
  }

  setTrot(p, save = false) {
    const b = new DataView(new ArrayBuffer(19));
    b.setUint16(0, p.cycle_ms, true);
    b.setFloat32(2, p.lift_deg, true); b.setFloat32(6, p.fwd_deg, true);
    b.setFloat32(10, p.back_deg, true); b.setFloat32(14, p.duty, true);
    b.setUint8(18, save ? 1 : 0);
    return this._ack(T.SET_TROT, new Uint8Array(b.buffer));
  }

  async getTrot() {
    const pkt = await this._exchange(T.GET_TROT, new Uint8Array(0), [T.TROT]);
    const b = new DataView(pkt.payload.buffer, pkt.payload.byteOffset, pkt.payload.byteLength);
    return {
      cycle_ms: b.getUint16(0, true), lift_deg: b.getFloat32(2, true), fwd_deg: b.getFloat32(6, true),
      back_deg: b.getFloat32(10, true), duty: b.getFloat32(14, true),
    };
  }

  /** Gait type: 0 = trot, 1 = crawl. Only changes while standing still. */
  setGait(kind, save = false) { return this._ack(T.SET_GAIT, Uint8Array.of(kind, save ? 1 : 0)); }

  async getGait() {
    const pkt = await this._exchange(T.GET_GAIT, new Uint8Array(0), [T.GAIT]);
    return pkt.payload[0];
  }

  async getBoot() {
    const pkt = await this._exchange(T.GET_BOOT, new Uint8Array(0), [T.BOOT]);
    return pkt.payload[0];
  }

  async status() {
    const pkt = await this._exchange(T.STATUS_REQ, new Uint8Array(0), [T.STATUS], 1200);
    const b = new DataView(pkt.payload.buffer, pkt.payload.byteOffset, pkt.payload.byteLength);
    return { mode: b.getUint8(0), pitch: b.getFloat32(1 + 4 * 4, true), roll: b.getFloat32(1 + 5 * 4, true) };
  }
}

/**
 * Web Bluetooth link (Bluefy on iPad, Chrome/Edge on desktop/Android).
 * If the radio link drops, it reconnects by itself (no device picker)
 * a few times before giving up. `events` may contain:
 *   reconnecting(attempt, max), reconnected(), lost()
 */
export async function connectBluetooth(events = {}) {
  if (!navigator.bluetooth) {
    throw new Error("This browser can't use Bluetooth. On iPad, open this page in the free 'Bluefy' app.");
  }
  const device = await navigator.bluetooth.requestDevice({
    filters: [{ namePrefix: "Automoton" }, { services: [UART_SERVICE] }],
    optionalServices: [UART_SERVICE],
  });

  const RETRIES = 6;
  let rx = null;
  let dataCb = () => {};
  let closedByUser = false;
  let reconnecting = false;
  const onNotify = (e) => {
    const v = e.target.value;
    dataCb(new Uint8Array(v.buffer, v.byteOffset, v.byteLength));
  };

  async function open() {
    const server = await device.gatt.connect();
    const service = await server.getPrimaryService(UART_SERVICE);
    rx = await service.getCharacteristic(UART_RX);
    const tx = await service.getCharacteristic(UART_TX);
    tx.removeEventListener("characteristicvaluechanged", onNotify);
    tx.addEventListener("characteristicvaluechanged", onNotify);
    await tx.startNotifications();
  }

  device.addEventListener("gattserverdisconnected", async () => {
    if (closedByUser || reconnecting) return;
    reconnecting = true;
    rx = null;
    for (let n = 1; n <= RETRIES && !closedByUser; n++) {
      events.reconnecting && events.reconnecting(n, RETRIES);
      await new Promise((r) => setTimeout(r, 300 * n));
      try {
        await open();
        reconnecting = false;
        events.reconnected && events.reconnected();
        return;
      } catch (_) { /* robot still out of reach: try again */ }
    }
    reconnecting = false;
    if (!closedByUser) events.lost && events.lost();
  });

  await open();
  return {
    name: device.name || "Automoton",
    async write(bytes) {
      for (let i = 0; i < bytes.length; i += 20) {
        const chunk = bytes.slice(i, i + 20);
        for (let attempt = 0; ; attempt++) {
          if (!rx) throw new Error("Bluetooth link is reconnecting");
          try {
            if (rx.writeValueWithResponse) await rx.writeValueWithResponse(chunk);
            else await rx.writeValue(chunk);
            break;
          } catch (e) {
            // One retry covers a busy radio ("GATT operation in progress").
            if (attempt >= 1 || !device.gatt.connected) throw e;
            await new Promise((r) => setTimeout(r, 40));
          }
        }
      }
    },
    onData(cb) { dataCb = cb; },
    close() {
      closedByUser = true;
      try { device.gatt.disconnect(); } catch (_) { /* already gone */ }
      events.lost && events.lost();
    },
  };
}
