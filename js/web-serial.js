// Chrome/Edge Web Serial Bridge (115200 baud) for live ESP32 USB testing & PID hot-tuning

export class Esp32SerialBridge {
  constructor({ onLine, onStatus }) {
    this.onLine = onLine;
    this.onStatus = onStatus;
    this.port = null;
    this.reader = null;
    this.writer = null;
    this.connected = false;
    this._keepReading = false;
  }

  static isSupported() {
    return typeof navigator !== 'undefined' && 'serial' in navigator;
  }

  async connect(baudRate = 115200) {
    if (!Esp32SerialBridge.isSupported()) {
      this.onStatus('Trình duyệt không hỗ trợ Web Serial (dùng Chrome/Edge trên máy tính).', 'warn');
      return false;
    }
    try {
      this.port = await navigator.serial.requestPort();
      await this.port.open({ baudRate });
      this.connected = true;
      this._keepReading = true;
      this.onStatus(`Đã kết nối ESP32 (${baudRate} baud)`, 'ok');
      this._startReadLoop();
      return true;
    } catch (err) {
      if (err && err.name === 'NotFoundError') {
        this.onStatus('Chưa chọn cổng COM.', 'idle');
      } else {
        this.onStatus(`Lỗi mở cổng Serial: ${err.message || err}`, 'danger');
      }
      return false;
    }
  }

  async _startReadLoop() {
    const decoder = new TextDecoderStream();
    const readableClosed = this.port.readable.pipeTo(decoder.writable).catch(() => {});
    this.reader = decoder.readable.getReader();
    let buf = '';
    try {
      while (this._keepReading) {
        const { value, done } = await this.reader.read();
        if (done) break;
        if (value) {
          buf += value;
          let nl;
          while ((nl = buf.indexOf('\n')) >= 0) {
            const line = buf.slice(0, nl).replace(/\r$/, '');
            buf = buf.slice(nl + 1);
            if (line.length > 0 && this.onLine) this.onLine(line);
          }
        }
      }
    } catch {
      // Port disconnected
    } finally {
      try { this.reader.releaseLock(); } catch {}
      await readableClosed;
      if (this.connected) await this.disconnect();
    }
  }

  async send(text) {
    if (!this.connected || !this.port || !this.port.writable) return false;
    const enc = new TextEncoder();
    const writer = this.port.writable.getWriter();
    try {
      await writer.write(enc.encode(text.endsWith('\n') ? text : `${text}\n`));
      return true;
    } catch (err) {
      this.onStatus(`Lỗi gửi Serial: ${err.message || err}`, 'danger');
      return false;
    } finally {
      writer.releaseLock();
    }
  }

  async disconnect() {
    this._keepReading = false;
    this.connected = false;
    try { if (this.reader) await this.reader.cancel(); } catch {}
    try { if (this.port) await this.port.close(); } catch {}
    this.port = null;
    this.reader = null;
    this.onStatus('Đã ngắt kết nối USB Serial', 'idle');
  }
}
