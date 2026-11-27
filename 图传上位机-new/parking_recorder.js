'use strict';
const fs = require('fs');
const path = require('path');
const { randomUUID } = require('crypto');
function eventLabel(params) {
    const labels = { ring_candidate: '识别到圆环候选', ring_confirmed: '圆环连续确认，执行停车',
        ring_visible: '仍识别到圆环', zebra_candidate: '识别到斑马线候选',
        zebra_visible: '仍识别到斑马线', start_zebra: '起点斑马线已记录',
        finish_zebra: '终点斑马线已确认', zebra_ignored: '斑马线未满足最小圈时',
        observed_disabled: '识别到标志，自动停车当前关闭', switch: '临时停车开关已确认',
        status: '停车状态查询', stop: '人工STOP', reset: '本轮已复位', boot: '无编码器停车初始化',
        cross_candidate: '识别到十字候选', cross_confirmed: '十字已确认，局部补线', cross_exit: '十字状态结束',
        command_error: '停车指令参数错误', command_rejected: '停车指令未执行', state: '停车状态变化' };
    return labels[params.event] || params.event || '停车事件';
}

// 每次车端连接独立目录；用车端拍摄时间节流，避免网络延迟/批量到达导致重复留图。
class ParkingRecorder {
    constructor(root, notify = () => {}) {
        this.root = root; this.notify = notify;
        this.session = new Date().toISOString().replace(/[:.]/g, '-') + '-' + randomUUID().slice(0, 8);
        this.directory = path.join(root, this.session);
        fs.mkdirSync(this.directory, { recursive: true });
        this.logFile = path.join(this.directory, 'events.jsonl');
        this.lastCaptureMs = null; this.pending = 0; this.chain = Promise.resolve();
    }
    enqueue(job) {
        if (this.pending >= 128) {
            this.notify({ type: 'status_info', message: '停车记录队列已满，当前记录丢弃' });
            return false;
        }
        ++this.pending;
        this.chain = this.chain.then(job).catch(error => {
            console.error('[Parking] record failed:', error.message);
            this.notify({ type: 'status_info', message: `停车记录失败: ${error.message}` });
        }).finally(() => { --this.pending; });
        return true;
    }
    event(params) {
        const record = { ...params, label: eventLabel(params), kind: 'event', host_received_at: new Date().toISOString() };
        return this.enqueue(() => fs.promises.appendFile(this.logFile, JSON.stringify(record) + '\n'));
    }
    image(params, jpeg) {
        if (params.evidence !== '1' || !jpeg.length) return false;
        if (!/^\d+$/.test(params.capture_ms || '') || !/^\d+$/.test(params.frame_id || '')) return false;
        const captured = Number(params.capture_ms);
        if (!Number.isSafeInteger(captured)) return false;
        if (this.lastCaptureMs !== null && captured - this.lastCaptureMs < 500) return false;
        const filename = `${params.capture_ms}_frame-${params.frame_id}.jpg`;
        const relative = `${this.session}/${filename}`;
        const received = new Date().toISOString();
        const accepted = this.enqueue(async () => {
            await fs.promises.writeFile(path.join(this.directory, filename), jpeg, { flag: 'wx' });
            const record = { ...params, label: eventLabel(params), kind: 'snapshot', host_received_at: received, image: relative };
            await fs.promises.appendFile(this.logFile, JSON.stringify(record) + '\n');
            this.notify({ ...record, type: 'parking_snapshot',
                image_url: '/parking-captures/' + relative });
        });
        if (accepted) this.lastCaptureMs = captured;
        return accepted;
    }
    flush() { return this.chain; }
}
module.exports = { ParkingRecorder, eventLabel };
