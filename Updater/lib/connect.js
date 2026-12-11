const SFTPClient = require("ssh2-sftp-client");
const { log } = require("./log");

const connectSFTP = async (ip, user, pass) => {
	const conn = new SFTPClient();
	await conn.connect({
		host: ip,
		username: user,
		password: pass,
		readyTimeout: 10000,
	});
	return conn;
};

async function connectAll(settings) {
	const {
		NUC_IP,
		NUC_USER,
		NUC_PASS,
		HEAD_IP,
		HEAD_USER,
		HEAD_PASS,
		BODY_IP,
		BODY_USER,
		BODY_PASS,
	} = settings;

	let NUC_SFTP = null;
	let HEAD_SFTP = null;
	let BODY_SFTP = null;

	try {
		NUC_SFTP = await connectSFTP(NUC_IP, NUC_USER, NUC_PASS);
		log("info", "NUC SFTP connected");
	} catch (err) {
		log("error", "Failed connectSFTP to NUC", err);
	}

	try {
		HEAD_SFTP = await connectSFTP(HEAD_IP, HEAD_USER, HEAD_PASS);
		log("info", "HEAD SFTP connected");
	} catch (err) {
		log("error", "Failed connect SFTP to HEAD", err);
	}

	try {
		BODY_SFTP = await connectSFTP(BODY_IP, BODY_USER, BODY_PASS);
		log("info", "BODY SFTP connected");
	} catch (err) {
		log("error", "Failed connect SFTP to BODY", err);
	}

	return { NUC_SFTP, HEAD_SFTP, BODY_SFTP };
}

const runCmd = (conn, cmd) => {
	return new Promise((resolve, reject) => {
		if (!conn) return reject(new Error("sftp connection not established"));

		let stdout = "";
		let stderr = "";

		conn.exec(cmd, (err, stream) => {
			if (err) return reject(err);

			stream.on("data", (data) => {
				stdout += data.toString();
			});

			stream.stderr.on("data", (data) => {
				stderr += data.toString();
			});

			stream.on("close", (code) => {
				if (code === 0) {
					resolve(stdout.trim());
				} else {
					reject(
						new Error(
							`exit code: ${code}, stderr: ${stderr.trim() || "No error message"}`,
						),
					);
				}
			});
		});
	});
};

module.exports = { connectAll, runCmd };
