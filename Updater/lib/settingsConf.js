const dotenv = require("dotenv");
const fs = require("fs");

const SETTINGS_KEYS = [
	"NUC_IP",
	"HEAD_IP",
	"BODY_IP",
	"PORT",
	"VIDEO_PORT",
	"NUC_HOMEDIR",
	"HEAD_HOMEDIR",
	"BODY_HOMEDIR",
	"NUC_USER",
	"HEAD_USER",
	"BODY_USER",
	"NUC_PASS",
	"HEAD_PASS",
	"BODY_PASS",
	"MANIPULATION_VELOCITY",
	"MANIPULATION_OFFSET",
	"PLACE_SIDE_OFFSET",
	"PLACE_YAW_OFFSET_DEG",
	"A_POINT_OFFSET",
	"B_POINT_OFFSET",
	"A_POINT",
	"A_POINT_ID",
	"B_POINT",
	"B_POINT_ID",
	"C_POINT",
	"C_POINT_ID",
	"WARNING_POWER",
	"WARNING_SAFETY_VOL_FIRST_PCT",
	"WARNING_SAFETY_TEMP",
];

const BARE_ASSIGNMENT = Symbol("bare_assignment");

/** @param {string} filePath @returns {Map<string, string | symbol>} */
function parseSettingsConfFile(filePath) {
	const content = fs.readFileSync(filePath, "utf8");
	const entries = new Map();

	for (const line of content.split(/\r?\n/)) {
		const trimmed = line.trim();
		if (!trimmed || trimmed.startsWith("#")) continue;

		const eqIndex = trimmed.indexOf("=");
		if (eqIndex === -1) continue;

		const key = trimmed.slice(0, eqIndex).trim();
		const rawValue = trimmed.slice(eqIndex + 1);

		if (rawValue.trim() === "") {
			entries.set(key, BARE_ASSIGNMENT);
			continue;
		}

		let value = rawValue.trim();
		if (value.startsWith('"') && value.endsWith('"') && value.length >= 2) {
			value = value.slice(1, -1);
		}

		entries.set(key, value);
	}

	return entries;
}

/**
 * Key must exist in settings.conf with a value after `=`.
 * Allowed: `KEY="0"`, `KEY=0`, `KEY=""` (explicit empty string).
 * Rejected: key missing, or bare `KEY=` with nothing after `=`.
 *
 * @param {string} filePath
 * @param {string[]} keys
 * @returns {{ ok: true } | { ok: false, error: string }}
 */
function assertSettingsConf(filePath, keys = SETTINGS_KEYS) {
	try {
		const entries = parseSettingsConfFile(filePath);
		const invalid = keys.filter((key) => {
			if (!entries.has(key)) return true;
			return entries.get(key) === BARE_ASSIGNMENT;
		});

		if (invalid.length > 0) {
			return {
				ok: false,
				error: `settings.conf invalid keys: ${invalid.join(", ")}`,
			};
		}

		return { ok: true };
	} catch (error) {
		return { ok: false, error: error.message };
	}
}

function loadSettingsConf(settingsPath) {
	try {
		const assertResult = assertSettingsConf(settingsPath);
		if (!assertResult.ok) {
			return assertResult;
		}

		dotenv.config({ path: settingsPath, quiet: true });

		return {
			ok: true,
			data: {
				NUC_IP: process.env.NUC_IP,
				HEAD_IP: process.env.HEAD_IP,
				BODY_IP: process.env.BODY_IP,
				NUC_HOMEDIR: process.env.NUC_HOMEDIR,
				HEAD_HOMEDIR: process.env.HEAD_HOMEDIR,
				BODY_HOMEDIR: process.env.BODY_HOMEDIR,
				NUC_USER: process.env.NUC_USER,
				HEAD_USER: process.env.HEAD_USER,
				BODY_USER: process.env.BODY_USER,
				NUC_PASS: process.env.NUC_PASS,
				HEAD_PASS: process.env.HEAD_PASS,
				BODY_PASS: process.env.BODY_PASS,
			},
		};
	} catch (error) {
		return { ok: false, error: error.message };
	}
}

module.exports = { SETTINGS_KEYS, assertSettingsConf, loadSettingsConf };
