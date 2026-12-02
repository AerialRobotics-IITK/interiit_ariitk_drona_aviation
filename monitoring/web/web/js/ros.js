// Minimal rosbridge v2 client (no external library): subscribe, publish, call service, reconnect.
(function (root) {
  const DW = (root.DW = root.DW || {});

  const ADVERTISE_AFTER_MS = 1200;

  class RosBridge {
    constructor(url) {
      this.url = url;
      this.ws = null;
      this.connected = false;
      this.subs = new Map(); // topic -> { type, cb, throttle, queue, lastRx }
      this.adverts = new Map(); // topic -> type
      this.advertised = new Set(); // topics advertised on the open socket
      this.calls = new Map(); // id -> { resolve, timer }
      this.seq = 0;
      this.onStatus = () => {};
      this.lastRx = 0;
      this.settled = false; // the first attempt has opened or failed: until then the page is "connecting", not "not connected"
      this.openedAt = 0; // performance.now() when the socket last opened
    }

    connect() {
      clearTimeout(this.retry);
      let ws;
      try {
        ws = new WebSocket(this.url);
      } catch (e) {
        this.retry = setTimeout(() => this.connect(), 2000);
        return;
      }
      this.ws = ws;
      // a socket that never opens (blocked port, wrong address) is dropped and tried again
      const openTimer = setTimeout(() => ws.readyState !== WebSocket.OPEN && this.drop(), 5000);
      ws.onopen = () => {
        clearTimeout(openTimer);
        if (ws !== this.ws) return;
        this.connected = true;
        this.settled = true;
        this.openedAt = this.lastRx = performance.now();
        // Subscribe first, advertise a moment later. rosbridge's publisher is "transient local": a topic subscribed
        // while it exists is only heard from publishers of that kind, so commands typed on the laptop
        // (/swarm/command) would never reach the page.
        this.advertised.clear();
        for (const topic of this.subs.keys()) this.sendSubscribe(topic);
        clearTimeout(this.advertTimer);
        this.advertTimer = setTimeout(() => this.adverts.forEach((type, topic) => this.sendAdvert(topic)), ADVERTISE_AFTER_MS);
        this.onStatus(true);
      };
      ws.onmessage = (event) => {
        if (ws !== this.ws) return;
        this.lastRx = performance.now();
        let m;
        try {
          m = JSON.parse(event.data);
        } catch (e) {
          return;
        }
        if (m.op === 'publish') {
          const s = this.subs.get(m.topic);
          if (s) {
            s.lastRx = performance.now();
            s.cb(m.msg);
          }
        } else if (m.op === 'service_response') {
          const c = this.calls.get(m.id);
          if (c) {
            clearTimeout(c.timer);
            this.calls.delete(m.id);
            c.resolve({ ok: m.result !== false, values: m.values });
          }
        }
      };
      ws.onclose = () => {
        clearTimeout(openTimer);
        if (ws === this.ws) this.drop();
      };
    }

    // closes the current socket (also a silently dead one) and schedules a new attempt
    drop() {
      const ws = this.ws;
      this.ws = null;
      if (ws) {
        ws.onopen = ws.onmessage = ws.onclose = null;
        try {
          ws.close();
        } catch (e) { /* already closed */ }
      }
      for (const c of this.calls.values()) {
        clearTimeout(c.timer);
        c.resolve({ ok: false, values: 'connection lost' });
      }
      this.calls.clear();
      const was = this.connected;
      this.connected = false;
      this.settled = true;
      if (was) this.onStatus(false);
      clearTimeout(this.retry);
      this.retry = setTimeout(() => this.connect(), 2000);
    }

    send(obj) {
      if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return false;
      this.ws.send(JSON.stringify(obj));
      return true;
    }

    sendSubscribe(topic) {
      const s = this.subs.get(topic);
      s.lastRx = performance.now();
      this.send({ op: 'subscribe', topic, type: s.type, throttle_rate: s.throttle, queue_length: s.queue });
    }

    subscribe(topic, type, cb, opts = {}) {
      this.subs.set(topic, { type, cb, throttle: opts.throttle || 0, queue: opts.queue || 0, lastRx: 0 });
      if (this.connected) this.sendSubscribe(topic);
    }

    // rosbridge picks the QoS when it subscribes; subscribing again picks up a publisher that appeared later
    resubscribeIfSilent(topic, silentMs) {
      const s = this.subs.get(topic);
      if (!s || !this.connected || performance.now() - s.lastRx < silentMs) return;
      this.send({ op: 'unsubscribe', topic });
      this.sendSubscribe(topic);
    }

    advertise(topic, type) {
      this.adverts.set(topic, type);
    }

    sendAdvert(topic) {
      if (this.advertised.has(topic) || !this.adverts.has(topic)) return;
      if (this.send({ op: 'advertise', topic, type: this.adverts.get(topic) })) this.advertised.add(topic);
    }

    publish(topic, msg) {
      this.sendAdvert(topic); // an Abort pressed right after connecting does not wait
      return this.send({ op: 'publish', topic, msg });
    }

    call(service, args = {}, timeoutMs = 3000) {
      return new Promise((resolve) => {
        const id = `call:${++this.seq}`;
        if (!this.send({ op: 'call_service', id, service, args })) {
          resolve({ ok: false, values: 'not connected' });
          return;
        }
        const timer = setTimeout(() => {
          this.calls.delete(id);
          resolve({ ok: false, values: 'no reply' });
        }, timeoutMs);
        this.calls.set(id, { resolve, timer });
      });
    }
  }

  DW.RosBridge = RosBridge;
})(typeof window !== 'undefined' ? window : globalThis);
