const fs = require("fs");
const { log } = require("./log");
const path = require("path");
const { runCmd } = require("./connect");

const updateBeta = async (destDir, localDir, sftp, destUIDir) => {
	if (!fs.existsSync(localDir)) {
		log("error", `can not find gamepad files to update  ${localDir}, exit now`);
		process.exit(1);
	}

	log("info", "Update gamepad server file and node env to NUC now...");

	//remove server file first
	await runCmd(sftp.client, `rm -rf ${destDir}`);
	await sftp.mkdir(destDir, true);

	let filesToUpload = fs.readdirSync(localDir);
	if (filesToUpload.length > 0) {
		for (const fileName of filesToUpload) {
			const src = path.join(localDir, fileName);
			const dest =
				fileName === "run_ui" ? destUIDir : path.posix.join(destDir, fileName);

			try {
				if (fileName === "run_ui") {
					await runCmd(
						sftp.client,
						`bash -c "screen -S themis -p ui -X stuff $'\\003'" 2>/dev/null || true`,
					);
					await runCmd(sftp.client, `sleep 1`);
				}
				await sftp.put(src, dest);
			} catch (err) {
				console.log(err);
				const label = fileName === "run_ui" ? "gamepad ui" : "gamepad files";
				log("error", `Failed to upload ${label} to server, exit now`);
				process.exit(1);
			}
		}
	}

	log("ok", "Gamepad server file and node env updated!");
};

const updateBash = async (
	bashPaths,
	NUC_SFTP,
	BODY_SFTP,
	NUC_HOMEDIR,
	BODY_HOMEDIR,
) => {
	for (const bashPath of Object.values(bashPaths)) {
		const src = path.join(bashPath.local);
		const dest = path.posix.join(
			bashPath.target === "NUC" ? NUC_HOMEDIR : BODY_HOMEDIR,
			bashPath.remote,
		);

		try {
			if (bashPath.target === "NUC") {
				await NUC_SFTP.put(src, dest);
				await runCmd(NUC_SFTP.client, `chmod +x ${dest}`);
			} else {
				await BODY_SFTP.put(src, dest);
				await runCmd(BODY_SFTP.client, `chmod +x ${dest}`);
			}
			log("info", `updated file on ${bashPath.target} ${dest}`);
		} catch (err) {
			console.log(err);
			log("error", `Failed to upload bash file to server, exit now`);
			process.exit(1);
		}
	}
	log("ok", "Gamepad Bash files updated!");
};

const updateService = async (servicePaths, sftp, NUC_PASS) => {
	for (const servicePath of Object.values(servicePaths)) {
		const local = servicePath.local;
		const tmp = servicePath.tmp;

		try {
			await sftp.put(local, tmp);
			await runCmd(
				sftp.client,
				`echo ${NUC_PASS} | sudo -S mv ${tmp} /etc/systemd/system/`,
			);
			log("info", `Service file ${servicePath.name} updated!`);
		} catch (err) {
			console.log(err);
			log("error", `Failed to upload service file to server, exit now`);
			process.exit(1);
		}
	}
	log("ok", "Gamepad service files updated!");
};

const setupDirectories = async (
	SFTP_NUC,
	SFTP_BODY,
	BODY_HOMEDIR,
	NUC_HOMEDIR,
) => {
	try {
		// --- 处理 BODY 	 ---
		log("info", `Create map and data directory on BODY...`);

		await runCmd(
			SFTP_BODY.client,
			`mkdir -p ${BODY_HOMEDIR}/map/ ${BODY_HOMEDIR}/data/`,
		);
		log("info", "BODY map & data dir created");

		// --- 处理 NUC  ---
		log("info", `Create PGM and database dir on NUC...`);
		// 同样合并路径
		const nucPath1 = `${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/assets/PGM/`;
		const nucPath2 = `${NUC_HOMEDIR}/THEMIS/THEMIS/Beta/assets/database/`;
		await runCmd(SFTP_NUC.client, `mkdir -p "${nucPath1}" "${nucPath2}"`);
		log("info", "NUC PGM & database dir created");
	} catch (err) {
		console.log(err);
		log("error", "Failed to create dir on NUC or BODY, exit now", err.message);
		process.exit(1);
	}
};

module.exports = { updateBeta, updateBash, updateService, setupDirectories };
