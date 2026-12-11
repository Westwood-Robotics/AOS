// logger.js
const isWin7 =
	process.platform === "win32" && parseFloat(require("os").release()) < 10;

// 颜色代码
const colors = {
	reset: "\x1b[0m",
	red: "\x1b[31m",
	green: "\x1b[32m",
	yellow: "\x1b[33m",
	blue: "\x1b[34m",
	magenta: "\x1b[35m",
	cyan: "\x1b[36m",
	white: "\x1b[37m",
	gray: "\x1b[90m",
	bgRed: "\x1b[41m",
	bold: "\x1b[1m",
};

function color(text, code) {
	if (isWin7) return text;
	return `${code}${text}${colors.reset}`;
}

function localTimestamp(date = new Date()) {
	const pad = (n) => String(n).padStart(2, "0");
	return `${date.getFullYear()}-${pad(date.getMonth() + 1)}-${pad(date.getDate())} ${pad(date.getHours())}:${pad(date.getMinutes())}:${pad(date.getSeconds())}`;
}

// 日志函数
function log(level, msg) {
	const timestamp = localTimestamp();

	switch (level) {
		case "info":
			console.log(color(`[${timestamp}] [INFO] ${msg}`, colors.cyan));
			break;
		case "ok":
			console.log(color(`[${timestamp}] [OK] ${msg}`, colors.green));
			break;
		case "warn":
			console.log(color(`[${timestamp}] [WARN] ${msg}`, colors.yellow));
			break;
		case "error":
			console.log(color(`[${timestamp}] [ERROR] ${msg}`, colors.red));
			break;
		case "title":
			console.log("\n" + color(`=== ${msg} ===`, colors.cyan));
			break;
		default:
			console.log(`${msg}`);
	}
}

module.exports = { log };
