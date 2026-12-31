// Run with FOB_ARCHIVE="$(cargo vesc build -p float-out-boy)" node --test crates/float-out-boy/tests/package.test.mjs
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { test } from "node:test";
import { runInNewContext } from "node:vm";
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

test("the ARM archive carries the current settings", () => {
    const raw = source("src/conf/settings.xml").toString("utf8");
    const payload = fields.get("lispData");
    const tags = (xml, tag) => Array.from(xml.matchAll(new RegExp(`<${tag}>([^<]*)</${tag}>`, "g")), (m) => m[1]);
    let inflated;
    for (let i = 4; i + 1 < payload.length; i++) {
        if (payload[i] !== 0x78 || ((payload[i] << 8) | payload[i + 1]) % 31 !== 0) continue;
        const size = payload.readUInt32BE(i - 4);
        if (size === 0 || size > raw.length) continue;
        try {
            const candidate = inflateSync(payload.subarray(i));
            if (candidate.length === size) {
                inflated = candidate.toString("utf8");
                break;
            }
        } catch {}
    }
    assert.ok(inflated, "expected a qCompress-framed settings XML stream in lispData");
    assert.ok(inflated.startsWith("<?xml") && inflated.includes("</ConfigParams>"));
    for (const tag of ["ser", "param", "enumNames", "longName"]) {
        assert.deepEqual(tags(inflated, tag), tags(raw, tag), `<${tag}> mismatch`);
    }
});

// Run the packaged JavaScript with only its VESC Tool dependencies stubbed.
const qml = fields.get("qmlFile").toString();
function section(start, stop) {
    const from = qml.indexOf(start);
    const to = qml.indexOf(stop, from);
    assert.ok(from >= 0 && to > from, start);
    return qml.slice(from, to);
}

test("the AppUI identifies this build from the rendered store description", () => {
    const pkg = { name: fields.get("name").toString(), description: fields.get("description").toString() };
    const loader = { reloadPackageArchive: () => [pkg], shouldShowPackage: () => true };
    runInNewContext(section("function getPackageVersion(", "Component.onCompleted:"), loader);
    assert.equal(loader.getPackageVersion("Float Out Boy"), "0.1.0");
});

const manager = {
    formatVersion: "1.0",
    board: { getFwVersion: () => [6, 6] },
    motorConfig: { batteryCells: 20 },
    packageConfig: { getParamDecimals: () => 2 },
};
runInNewContext([
    section("function versionMajorMinor(", "function cmpVersion("),
    section("readonly property string packageName:", "readonly property int maxTunes:"),
    section("function replaceProperty(", "function onUpdate("),
    section("function convertFromOldFormat(", "function createBackup("),
    section("function parseStored(", "function loadConfig("),
    section("function normalizeArchiveTune(", "Component.onCompleted:"),
].join("\n").replace(/^(?:readonly )?property (?:var|string) (\w+):/gm, "var $1 = "), manager);

test("archive CSV remains eligible until explicitly converted", () => {
    const [raw] = manager.parseCsv("_name,Trail\r\ndouble_kp,22.5\r\n");
    manager.tuneStorage = { tuneArchive: JSON.stringify([raw]) };
    const tune = manager.normalizeArchiveTune(manager.loadTuneArchive()[0]);
    assert.equal(tune.settings.kp, 22.5);
    assert.equal(manager.canConvertFrom12(tune), true);
    manager.applyTorqueConversion(tune, [{ name: "kp", newValue: 30 }]);
    assert.equal(tune.settings.kp, 30);
    assert.equal(manager.canConvertFrom12(manager.normalizeArchiveTune(tune)), false);
});

test("unversioned archive tunes offer conversion and modern tunes stay unchanged", () => {
    for (const pkg of [undefined, { name: "Refloat" }, { name: "Float Out Boy", version: "" }]) {
        const tune = manager.normalizeArchiveTune({ package: pkg, settings: {} });
        assert.equal(manager.canConvertFrom12(tune), true);
    }
    const modern = { package: { name: "Refloat", version: "1.3.0" }, settings: {} };
    assert.equal(manager.canConvertFrom12(manager.normalizeArchiveTune(modern)), false);
});

test("1.1 voltage and 1.2 LED settings migrate before optional torque conversion", () => {
    const tune = manager.normalizeArchiveTune({
        package: { name: "Refloat", version: "1.1.0" },
        settings: [{ name: "tiltback_hv", value: 84 }, { name: "leds.status.duty_threshold", value: 0.8 }],
    });
    assert.equal(tune.settings.tiltback_hv, 4.2);
    assert.equal(tune.settings["leds.status.motor_utilization_threshold"], 0.8);
    assert.equal(manager.canConvertFrom12(tune), true);
});

test("older AppUI builds stamped the CSV cache with their own version", () => {
    const cached = { name: "Street", settings: { kp: 20 }, package: { name: "Float Out Boy", version: "1.3.0" } };
    manager.tuneStorage = { tuneArchive: JSON.stringify([cached]) };
    assert.equal(manager.canConvertFrom12(manager.loadTuneArchive()[0]), true);
    assert.equal(manager.canConvertFrom12(manager.normalizeArchiveTune(cached)), false);
});

test("conversion never relabels another package's backup as Float Out Boy", () => {
    const foreign = { package: { name: "Other", version: "1.2.0" }, settings: {} };
    assert.equal(manager.canConvertFrom12(manager.normalizeArchiveTune(foreign)), false);
    assert.equal(foreign.package.name, "Other");
});
