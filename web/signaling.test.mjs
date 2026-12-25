import { test } from 'node:test';
import assert from 'node:assert/strict';
import { SignalingClient, defaultSignalingUrl } from './signaling.js';

class FakeSocket {
  constructor(url) {
    FakeSocket.instances.push(this);
    this.url = url;
    this.readyState = 0;
    this.sent = [];
    this.closed = false;
  }
  open() {
    this.readyState = 1;
    this.onopen?.({});
  }
  send(data) {
    this.sent.push(JSON.parse(data));
  }
  close() {
    this.readyState = 3;
    this.closed = true;
  }
  receive(payload) {
    this.onmessage?.({ data: JSON.stringify(payload) });
  }
  failClose() {
    this.readyState = 3;
    this.onclose?.({ code: 1006 });
  }
}
FakeSocket.instances = [];

test('default signalling URL is derived from the page origin', () => {
  assert.equal(defaultSignalingUrl({ protocol: 'https:', host: 'robot.example' }), 'wss://robot.example/ws');
  assert.equal(defaultSignalingUrl({ protocol: 'http:', host: 'localhost:8080' }), 'ws://localhost:8080/ws');
  assert.equal(defaultSignalingUrl(null), '');
});

test('pairing flow sends hello then auth, stores token, answers ping and routes relays', () => {
  FakeSocket.instances = [];
  const ready = [];
  const relays = [];
  const statuses = [];
  const errors = [];
  const states = [];
  const client = new SignalingClient({
    url: 'ws://example/ws',
    WebSocketClass: FakeSocket,
    autoRefresh: false,
    onReady: (message) => ready.push(message),
    onRelay: (message) => relays.push(message),
    onEndpointStatus: (endpoints) => statuses.push(endpoints),
    onError: (message) => errors.push(message),
    onStateChange: (status) => states.push(status),
  });
  client.connect({ pairingCode: 'ABCD-EFGH' });
  const socket = FakeSocket.instances[0];
  assert.equal(client.state, 'connecting');
  socket.open();
  assert.deepEqual(socket.sent[0], { type: 'hello' });
  socket.receive({ type: 'hello', robot_id: 'robot' });
  assert.deepEqual(socket.sent[1], { type: 'auth', pairing_code: 'ABCD-EFGH' });
  socket.receive({
    type: 'ready', session_id: 'sid', robot_id: 'robot', role: 'operator',
    token: 'jwt', token_expires_at: 1000, endpoints: [], ice_servers: [],
  });
  assert.equal(ready.length, 1);
  assert.equal(client.token, 'jwt');
  assert.equal(client.state, 'ready');
  assert.equal(client.isOpen, true);
  socket.receive({ type: 'ping', ts: 5 });
  assert.deepEqual(socket.sent[socket.sent.length - 1], { type: 'pong', ts: 5 });
  socket.receive({ type: 'answer', endpoint: 'av', sdp: 'v=0' });
  socket.receive({ type: 'bye', reason: 'busy', max_viewers: 4 });
  assert.equal(relays.length, 2);
  assert.equal(relays[0].endpoint, 'av');
  assert.equal(relays[1].reason, 'busy');
  socket.receive({ type: 'endpoint_status', endpoints: [{ endpoint: 'av', online: true }] });
  assert.deepEqual(statuses[0], [{ endpoint: 'av', online: true }]);
  socket.receive({ type: 'error', error: 'forbidden', message: 'kicked' });
  assert.equal(errors[0].error, 'forbidden');
  client.sendOffer('data', 'sdp', { iceRestart: true });
  assert.deepEqual(socket.sent[socket.sent.length - 1], {
    type: 'offer', endpoint: 'data', sdp: 'sdp', ice_restart: true,
  });
  client.sendCandidate('data', 'candidate:1', '1');
  assert.deepEqual(socket.sent[socket.sent.length - 1], {
    type: 'candidate', endpoint: 'data', candidate: 'candidate:1', mid: '1',
  });
  assert.ok(states.includes('ready'));
  client.disconnect();
  assert.equal(client.isOpen, false);
  assert.equal(socket.closed, true);
});

test('session token auth, refresh scheduling and close callback', () => {
  FakeSocket.instances = [];
  const timers = [];
  const closes = [];
  const client = new SignalingClient({
    url: 'ws://example/ws',
    WebSocketClass: FakeSocket,
    nowFn: () => 0,
    setTimeoutFn: (fn, delay) => { timers.push({ fn, delay }); return timers.length; },
    clearTimeoutFn: () => {},
    onClose: (event) => closes.push(event),
  });
  client.connect({ sessionToken: 'old-token' });
  const socket = FakeSocket.instances[0];
  socket.open();
  socket.receive({ type: 'hello' });
  assert.deepEqual(socket.sent[1], { type: 'auth', session_token: 'old-token' });
  socket.receive({
    type: 'ready', session_id: 'sid', robot_id: 'robot', role: 'operator',
    token: 'new-token', token_expires_at: 900,
  });
  assert.equal(client.token, 'new-token');
  assert.equal(timers.length, 1);
  assert.equal(timers[0].delay, 900_000 - 60_000);
  client.refreshToken();
  assert.deepEqual(socket.sent[socket.sent.length - 1], {
    type: 'auth', session_token: 'new-token',
  });
  timers[0].fn();
  assert.equal(socket.sent[socket.sent.length - 1].type, 'auth');
  socket.failClose();
  assert.equal(closes.length, 1);
  assert.equal(client.state, 'closed');
});
