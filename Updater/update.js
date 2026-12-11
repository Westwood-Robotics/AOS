const path = require("path");
const { connectAll, runCmd } = require("./lib/connect");
const { loadSettingsConf } = require("./lib/settingsConf");
const { log } = require("./lib/log");
const {
	updateBeta,
	updateBash,
	updateService,
	setupDirectories,
} = require("./lib/utils");
const {
	BASH_PATHS,
	BETA_PATHS,
	SERVICE_PATHS,
} = require("./lib/gamepadFilePath");

const isPackaged =
	process.pkg ||
	typeof process.pkg !== "undefined" ||
	process.execPath.includes("snapshot");
const rootDir = isPackaged ? path.dirname(process.execPath) : __dirname;

async function main() {
	const settingsConfPath = path.join(rootDir, "settings.conf");
	const result = loadSettingsConf(settingsConfPath);
	if (!result.ok) {
		console.error(result.error);
		process.exit(1);
	}

	const { NUC_SFTP, HEAD_SFTP, BODY_SFTP } = await connectAll(result.data);
	const { NUC_HOMEDIR, BODY_HOMEDIR, NUC_PASS, HEAD_HOMEDIR } = result.data;

	const HEAD_REMOTE_DIR = `${HEAD_HOMEDIR}/THEMIS/THEMIS`;
	const BODY_REMOTE_DIR = `${BODY_HOMEDIR}/THEMIS/THEMIS`;
	const NUC_REMOTE_DIR = `${NUC_HOMEDIR}/THEMIS/THEMIS`;
	const UI_REMOTE_DIR = `${NUC_HOMEDIR}/THEMIS/THEMIS/Startup/run_ui`;

	const HEAD_LOCAL_DIR = path.join(rootDir, "..", "Head Jetson/THEMIS/THEMIS");
	const BODY_LOCAL_DIR = path.join(rootDir, "..", "Body Jetson/THEMIS/THEMIS");
	const NUC_LOCAL_DIR = path.join(rootDir, "..", "Main PC/THEMIS/THEMIS");

	if (NUC_SFTP && HEAD_SFTP && BODY_SFTP) {
		// =========================================================================
		// 1. HEAD Jetson
		//    Local:  ../Head Jetson/THEMIS/THEMIS
		//    Remote: $HEAD_HOMEDIR/THEMIS/THEMIS → scripts/setup.sh
		// =========================================================================
		log("warn", "Update HEAD PC...");
		await HEAD_SFTP.mkdir(HEAD_REMOTE_DIR, true);
		await HEAD_SFTP.uploadDir(HEAD_LOCAL_DIR, HEAD_REMOTE_DIR);
		await runCmd(
			HEAD_SFTP.client,
			`bash "${HEAD_REMOTE_DIR}/scripts/setup.sh"`,
		);
		log("ok", "HEAD PC updated successfully");

		// =========================================================================
		// 2. BODY Jetson
		//    Local:  ../Body Jetson/THEMIS/THEMIS
		//    Remote: $BODY_HOMEDIR/THEMIS/THEMIS → scripts/setup.sh
		// =========================================================================
		log("warn", "Update BODY PC...");
		await BODY_SFTP.mkdir(BODY_REMOTE_DIR, true);
		await BODY_SFTP.uploadDir(BODY_LOCAL_DIR, BODY_REMOTE_DIR);

		await runCmd(
			BODY_SFTP.client,
			`bash "${BODY_REMOTE_DIR}/scripts/setup.sh"`,
		);
		log("ok", "BODY PC updated successfully");

		// =========================================================================
		// 3. NUC (Main PC)
		//    Local:  ../Main PC/THEMIS/THEMIS
		//    Remote: $NUC_HOMEDIR/THEMIS/THEMIS → Beta/scripts/setup.sh
		// =========================================================================
		log("warn", "Update NUC PC...");
		await NUC_SFTP.mkdir(NUC_REMOTE_DIR, true);
		await NUC_SFTP.uploadDir(NUC_LOCAL_DIR, NUC_REMOTE_DIR);

		await runCmd(
			NUC_SFTP.client,
			`bash "${NUC_REMOTE_DIR}/Beta/scripts/setup.sh"`,
		);
		log("ok", "NUC PC (Main PC) updated successfully");

		// =========================================================================
		// 4. Gamepad (NUC only)
		//    release/ + bash/ + systemd → setup_server.sh
		//    Mirrors bash/gamepad/update.sh
		// =========================================================================
		log("warn", "Update gamepad on NUC...");

		await setupDirectories(NUC_SFTP, BODY_SFTP, BODY_HOMEDIR, NUC_HOMEDIR);

		await updateBeta(
			BETA_PATHS.remote,
			BETA_PATHS.local,
			NUC_SFTP,
			UI_REMOTE_DIR,
		);
		await updateBash(
			BASH_PATHS,
			NUC_SFTP,
			BODY_SFTP,
			NUC_HOMEDIR,
			BODY_HOMEDIR,
		);

		await updateService(SERVICE_PATHS, NUC_SFTP, NUC_PASS);
		await runCmd(
			NUC_SFTP.client,
			`bash "${NUC_HOMEDIR}"/THEMIS/THEMIS/Beta/server/setup_server.sh`,
		);
		log("ok", "Gamepad updated successfully");
		process.exit(0);
	} else {
		log(`error`, `Updater failed to connect to all devices, exit now`);
		process.exit(1);
	}
}

main().catch((err) => {
	log("error", `Updater failed ${err}, exit now`);
	process.exit(1);
});
