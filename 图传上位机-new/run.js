const WebSocket = require('ws');
const fs = require('fs');
const http = require('http');
const path = require('path');
const { ParkingRecorder, eventLabel } = require('./parking_recorder');
const parkingLogRoot = path.resolve(process.env.PARKING_LOG_DIR || path.join(__dirname, 'parking_logs'));
// 5ms 编码器采样：车端把 `ENC,seq,ts_ms,...` 按 50ms 批量发上来，这里只落盘，不转发给网页。
const encoderLogRoot = path.resolve(process.env.ENCODER_LOG_DIR || path.join(__dirname, 'encoder_logs'));
let encoderLogStream = null;
let encoderLogCount = 0;
let encoderLogLastReport = 0;
const carPort = Number(process.env.CAR_PORT ?? 3000);
const browserPort = Number(process.env.BROWSER_PORT ?? 3001);
const httpPort = Number(process.env.HTTP_PORT ?? 8080);
let parkingStatus = null;

let img_idx = 0;
let carSocket = null;
let carConnected = false;
let imageStorageEnabled = false;

// 3000 端口：车端 WebSocket 连接。
const wssReceive = new WebSocket.Server({ port: carPort });
wssReceive.on('listening', () => console.log(`WebSocket car port: ${wssReceive.address().port}`));

// 3001 端口：网页浏览器连接。
const wssSend = new WebSocket.Server({ port: browserPort });
wssSend.on('listening', () => console.log(`WebSocket browser port: ${wssSend.address().port}`));
console.log('Image storage default: off');

function ensureDirectoryExists(dirPath) {
    if (!fs.existsSync(dirPath)) {
        fs.mkdirSync(dirPath, { recursive: true });
    }
}

function encoderLogOpen() {
    if (encoderLogStream) return encoderLogStream;
    ensureDirectoryExists(encoderLogRoot);
    const stamp = new Date().toISOString().replace(/[:.]/g, '-');
    const file = path.join(encoderLogRoot, `enc_${stamp}.csv`);
    encoderLogStream = fs.createWriteStream(file, { flags: 'a' });
    encoderLogStream.write('seq,ts_ms,run,road,speed_l,speed_r,raw_l,raw_r,pwm_l,pwm_r,ref,servo,fault\n');
    console.log(`encoder log: ${file}`);
    return encoderLogStream;
}

function handleEncoderLog(text) {
    const stream = encoderLogOpen();
    let lines = 0;
    for (const line of text.split('\n')) {
        const trimmed = line.trim();
        if (trimmed.startsWith('ENC,')) {
            stream.write(trimmed.slice(4) + '\n');
            ++lines;
        }
    }
    encoderLogCount += lines;
    const now = Date.now();
    if (now - encoderLogLastReport >= 1000) {
        encoderLogLastReport = now;
        console.log(`[ENC] ${encoderLogCount} samples, ${lines} in last batch`);
    }
}

ensureDirectoryExists('./image');
ensureDirectoryExists('./data');

// 解析车端二进制图像帧：
// [1B TYPE=0x01][4B meta length][meta text][JPEG data]
function parseVehicleImageFrame(message) {
    if (!message || message.length < 5) {
        return null;
    }
    const frameType = message.readUInt8(0);
    if (frameType !== 0x01) {
        return null;
    }
    const metaLen = message.readUInt32BE(1);
    if (message.length < 5 + metaLen) {
        return null;
    }
    const metaText = message.slice(5, 5 + metaLen).toString('utf8');
    const imageData = message.slice(5 + metaLen);
    return { metaText, imageData };
}

function parseMetaText(metaText) {
    const params = {};
    if (!metaText) {
        return params;
    }
    metaText.split(';').forEach((item) => {
        const separator = item.indexOf('=');
        if (separator > 0) {
            const key = item.substring(0, separator).trim();
            const value = item.substring(separator + 1).trim();
            params[key] = value;
        }
    });
    return params;
}

function saveParamsToFile(params, filePath) {
    try {
        let content = '';
        for (const [name, value] of Object.entries(params)) {
            content += `${name}: ${value}\n`;
        }
        fs.writeFileSync(filePath, content, 'utf8');
        return true;
    } catch (error) {
        console.error('save params failed:', error);
        return false;
    }
}

function broadcastToBrowsers(payload) {
    const text = JSON.stringify(payload);
    wssSend.clients.forEach((client) => {
        if (client.readyState === WebSocket.OPEN) {
            client.send(text);
        }
    });
}

// 车端连接 3000 端口。
wssReceive.on('connection', (ws) => {
    if (carSocket && carSocket !== ws) carSocket.close();
    carSocket = ws;
    carConnected = true;
    parkingStatus = null;
    let recorder = null;
    try { recorder = new ParkingRecorder(parkingLogRoot, broadcastToBrowsers); }
    catch (error) { broadcastToBrowsers({ type: 'status_info', message: `无法建立停车记录目录: ${error.message}` }); }
    let lastDisplayedFrame = -1;
    ws.send('PARKING_STATUS');
    console.log('car connected to port 3000');

    ws.on('message', (message, isBinary) => {
        if (carSocket !== ws) return;
        if (isBinary) {
            const frame = parseVehicleImageFrame(message);
            if (!frame) {
                console.error('invalid vehicle image frame');
                return;
            }

            const params = parseMetaText(frame.metaText);
            if (recorder) recorder.image(params, frame.imageData);
            const currentIndex = img_idx;
            const txtFilePath = `./data/${currentIndex}.txt`;
            const imageFilePath = `./image/${currentIndex}.jpg`;
            img_idx++;

            // 只有打开图像存储开关时才写入文件。
            if (imageStorageEnabled === true && params.evidence !== '1') {
                saveParamsToFile(params, txtFilePath);
                if (frame.imageData.length > 0) {
                    fs.writeFile(imageFilePath, frame.imageData, (err) => {
                        if (err) {
                            console.error('save image failed:', err);
                        }
                    });
                }
            }

            // 浏览器始终显示图像数据，不受存储开关影响。
            const frameNumber = Number(params.frame_id);
            if (params.frame_id && Number.isFinite(frameNumber) && frameNumber < lastDisplayedFrame) return;
            if (params.frame_id && Number.isFinite(frameNumber)) lastDisplayedFrame = frameNumber;
            broadcastToBrowsers({
                type: 'new_image',
                image: frame.imageData.length > 0 ? frame.imageData : null,
                idx: currentIndex,
                params,
                saved: (imageStorageEnabled === true),
            });
        } else {
            const text = message.toString('utf8');
            if (text.startsWith('ENC,')) {
                // 5ms 编码器采样批次：写 encoder_logs/*.csv，不广播，避免刷爆网页日志。
                handleEncoderLog(text);
                return;
            }
            if (text.startsWith('PARKING_EVENT;')) {
                const params = parseMetaText(text);
                params.label = eventLabel(params);
                console.log(`[${new Date().toISOString()}] ${params.label} frame=${params.frame_id || '--'} ` +
                    `capture=${params.capture_ms || '--'}ms event=${params.timestamp_ms || '--'}ms state=${params.state || '--'}`);
                if (recorder) recorder.event(params);
                parkingStatus = params;
                broadcastToBrowsers({ type: 'parking_status', status: params });
            } else console.log('car text:', text);
            broadcastToBrowsers({ type: 'vehicle_message', message: text });
        }
    });

    ws.on('close', () => {
        if (carSocket !== ws) return;
        carConnected = false;
        carSocket = null;
        parkingStatus = null;
        broadcastToBrowsers({ type: 'parking_status', status: null });
        console.log('car disconnected');
    });
});

// 网页连接 3001 端口。
wssSend.on('connection', (ws) => {
    console.log('browser connected to port 3001');

    // 新网页连接时同步当前图像存储开关状态。
    ws.send(JSON.stringify({
        type: 'image_storage_state',
        enabled: imageStorageEnabled,
    }));
    ws.send(JSON.stringify({ type: 'parking_status', status: parkingStatus }));

    ws.on('message', (message) => {
        let data = null;
        try {
            data = JSON.parse(message.toString());
        } catch (error) {
            ws.send(JSON.stringify({
                type: 'status_info',
                message: 'JSON parse failed',
            }));
            return;
        }

        if (data.type === 'command') {
            const command = String(data.data || '').trim();
            if (!command) {
                ws.send(JSON.stringify({
                    type: 'status_info',
                    message: 'empty command',
                }));
                return;
            }
            if (carSocket && carSocket.readyState === WebSocket.OPEN) {
                carSocket.send(command);
                ws.send(JSON.stringify({ type: 'command_ack', data: command }));
            } else {
                ws.send(JSON.stringify({
                    type: 'status_info',
                    message: 'car is not connected',
                }));
            }
            return;
        }

        if (data.type === 'heartbeat') {
            ws.send(JSON.stringify({
                type: 'heartbeat_response',
                status: carConnected,
                timestamp: data.timestamp,
            }));
            return;
        }

        if (data.type === 'set_image_storage') {
            imageStorageEnabled = (data.enabled === true);
            console.log('image storage:', imageStorageEnabled ? 'on' : 'off');
            broadcastToBrowsers({
                type: 'image_storage_state',
                enabled: imageStorageEnabled,
            });
            return;
        }

        // 兼容旧版发车/帧率命令；新版网页统一走 command。
        if (data.type === 'start') {
            if (carSocket && carSocket.readyState === WebSocket.OPEN) {
                carSocket.send(data.frameRate === 0 ? 'STOP' : 'START');
            }
            return;
        }
        if (data.type === 'set_fps') {
            if (carSocket && carSocket.readyState === WebSocket.OPEN) {
                carSocket.send(`SET_FPS,${data.value}`);
            }
            return;
        }

        ws.send(JSON.stringify({
            type: 'status_info',
            message: `unknown browser message: ${data.type}`,
        }));
    });

    ws.on('close', () => {
        console.log('browser disconnected');
    });
});

const server = http.createServer((req, res) => {
    if (req.url === '/' || req.url === '/index.html') {
        const filePath = path.join(__dirname, 'web.html');
        fs.readFile(filePath, (err, data) => {
            if (err) {
                res.writeHead(500);
                res.end('Error loading web.html');
            } else {
                res.writeHead(200, { 'Content-Type': 'text/html; charset=utf-8' });
                res.end(data.toString('utf8').replace('</head>',
                    `<script>window.UPPER_WS_PORT=${wssSend.address().port};</script></head>`));
            }
        });
    } else if ((req.url || '').startsWith('/parking-captures/')) {
        let relative;
        try { relative = decodeURIComponent(req.url.slice('/parking-captures/'.length).split('?')[0]); }
        catch (_) { res.writeHead(400); res.end('Bad path'); return; }
        const target = path.resolve(parkingLogRoot, relative);
        const safe = target.startsWith(parkingLogRoot + path.sep) && path.extname(target) === '.jpg';
        if (!safe) { res.writeHead(403); res.end('Forbidden'); return; }
        fs.readFile(target, (err, data) => {
            if (err) { res.writeHead(404); res.end('Not Found'); }
            else { res.writeHead(200, { 'Content-Type': 'image/jpeg', 'Cache-Control': 'no-store' }); res.end(data); }
        });
    } else {
        res.writeHead(404);
        res.end('Not Found');
    }
});

server.listen(httpPort, () => {
    console.log(`HTTP server started on port ${server.address().port}`);
    if (process.send) process.send({ type: 'ready', car: wssReceive.address().port,
        browser: wssSend.address().port, http: server.address().port });
});
