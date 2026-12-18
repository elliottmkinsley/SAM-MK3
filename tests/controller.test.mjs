import test from "node:test";
import assert from "node:assert/strict";
import { buildPacket, MODE, PacketParser, Robot, T } from "../WebApp/protocol.js";
import { connectMock } from "../WebApp/mock.js";

test("the parser recovers after noise and a corrupt checksum", () => {
  const broken = buildPacket(T.PING);
  broken[broken.length - 1] ^= 1;
  const status = buildPacket(T.STATUS, Uint8Array.of(1, 2, 3));
  const parser = new PacketParser();
  assert.deepEqual(parser.feed([0, 1, ...broken, ...status.slice(0, 2)]), []);
  assert.deepEqual(parser.feed(status.slice(2)), [
    { type: T.STATUS, payload: Uint8Array.of(1, 2, 3) },
  ]);
});

test("the practice link queues requests and reassembles a multi-packet status", async () => {
  const link = await connectMock();
  const robot = new Robot(link);
  const [pong, status, boot] = await Promise.all([robot.ping(), robot.status(), robot.getBoot()]);
  assert.equal(pong.type, T.PONG);
  assert.equal(status.mode, MODE.STAND);
  assert.ok(Number.isFinite(status.pitch) && Number.isFinite(status.roll));
  assert.equal(boot, MODE.STAND);
  await robot.setDrive(0.75, -0.25);
  assert.deepEqual(link.state.drive, [0.75, -0.25]);
  link.close();
});

test("trot and crawl retain separate settings and a moving robot rejects a gait change", async () => {
  const link = await connectMock();
  const robot = new Robot(link);
  assert.equal(await robot.getGait(), 0);
  const trot = await robot.getTrot();
  await robot.setMode(MODE.FAST_TROT);
  await assert.rejects(robot.setGait(1), /bad mode/);
  await robot.setMode(MODE.STAND);
  await robot.setGait(1);
  const crawl = await robot.getTrot();
  assert.notEqual(trot.cycle_ms, crawl.cycle_ms);
  await robot.setTrot({ ...crawl, cycle_ms: 1500 });
  assert.equal((await robot.getTrot()).cycle_ms, 1500);
  await robot.setGait(0);
  assert.deepEqual(await robot.getTrot(), trot);
  link.close();
});
