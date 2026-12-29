// Run with FOB_ARCHIVE="$(cargo vesc build -p float-out-boy)" node --test crates/float-out-boy/tests/package.test.mjs
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { test } from "node:test";
import { inflateSync } from "node:zlib";

const source = (path) => readFileSync(new URL("../" + path, import.meta.url));
const archive = readFileSync(process.env.FOB_ARCHIVE);
const packet = inflateSync(archive.subarray(4));
assert.equal(packet.length, archive.readUInt32BE());
const fields = new Map();
for (let i = packet.indexOf(0) + 1; i < packet.length; ) {
    const end = packet.indexOf(0, i);
    assert.ok(end > i);
    const size = packet.readUInt32BE(end + 1);
    fields.set(packet.toString("utf8", i, end), packet.subarray(end + 5, end + 5 + size));
    i = end + 5 + size;
}

test("the ARM archive carries both store icons", () => {
    assert.deepEqual(fields.get("icon"), source("package/resources/icon.svg"));
    assert.deepEqual(fields.get("iconLight"), source("package/resources/icon_light.svg"));
});
