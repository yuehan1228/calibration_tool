(function() {
    const STORAGE_KEY = 'gnss_stream_settings_v1';

    const dom = {
        backdrop: document.getElementById('gnss_modal_backdrop'),
        title: document.getElementById('gnss_modal_title'),
        subtitle: document.getElementById('gnss_modal_subtitle'),
        closeBtn: document.getElementById('gnss_modal_close_btn'),
        closeFooterBtn: document.getElementById('gnss_modal_close_footer_btn'),
        channel: document.getElementById('gnss_modal_channel'),
        bridgeGroup: document.getElementById('gnss_modal_bridge_group'),
        bridgeUrl: document.getElementById('gnss_modal_bridge_url'),
        checkBridgeBtn: document.getElementById('gnss_modal_check_bridge_btn'),
        bridgeStatus: document.getElementById('gnss_modal_bridge_status'),
        bridgeTip: document.getElementById('gnss_modal_bridge_tip'),
        protocol: document.getElementById('gnss_modal_protocol'),
        hostLabel: document.getElementById('gnss_modal_host_label'),
        host: document.getElementById('gnss_modal_host'),
        port: document.getElementById('gnss_modal_port'),
        connectBtn: document.getElementById('gnss_modal_connect_btn'),
        disconnectBtn: document.getElementById('gnss_modal_disconnect_btn'),
        connStatus: document.getElementById('gnss_modal_conn_status'),
        errorBox: document.getElementById('gnss_modal_error'),
        togglePauseBtn: document.getElementById('gnss_modal_toggle_pause_btn'),
        clearBtn: document.getElementById('gnss_modal_clear_btn'),
        onlyValid: document.getElementById('gnss_modal_only_valid'),
        onlyFixed: document.getElementById('gnss_modal_only_fixed'),
        selectAllBtn: document.getElementById('gnss_modal_select_all_btn'),
        unselectAllBtn: document.getElementById('gnss_modal_unselect_all_btn'),
        counter: document.getElementById('gnss_modal_counter'),
        tbody: document.getElementById('gnss_modal_tbody'),
        preview: document.getElementById('gnss_modal_preview'),
        undoWrap: document.getElementById('gnss_modal_undo_wrap'),
        updateUndo: document.getElementById('gnss_modal_update_undo'),
        applyBtn: document.getElementById('gnss_modal_apply_btn'),
    };

    if (!dom.backdrop) return;

    const state = {
        isOpen: false,
        mode: 'point', // 'point' | 'series'
        onApply: null,
        paused: false,
        connected: false,
        lastSeq: 0,
        pollTimer: null,
        pollInFlight: false,
        records: [],           // [{ seq, timestamp, raw, parsed }]
        selectedSeqs: new Set(),
    };

    function loadSettings() {
        try {
            const saved = JSON.parse(localStorage.getItem(STORAGE_KEY) || '{}');
            if (saved.channel) dom.channel.value = saved.channel;
            if (saved.bridgeUrl) dom.bridgeUrl.value = saved.bridgeUrl;
            if (saved.protocol) dom.protocol.value = saved.protocol;
            if (saved.host !== undefined) dom.host.value = saved.host;
            if (saved.port !== undefined) dom.port.value = saved.port;
            if (typeof saved.onlyValid === 'boolean') dom.onlyValid.checked = saved.onlyValid;
            if (typeof saved.onlyFixed === 'boolean') dom.onlyFixed.checked = saved.onlyFixed;
        } catch {
            // 忽略本地存储异常
        }
        updateChannelUI();
        updateProtocolUI();
    }

    function saveSettings() {
        try {
            localStorage.setItem(STORAGE_KEY, JSON.stringify({
                channel: dom.channel.value,
                bridgeUrl: dom.bridgeUrl.value.trim(),
                protocol: dom.protocol.value,
                host: dom.host.value.trim(),
                port: dom.port.value.trim(),
                onlyValid: dom.onlyValid.checked,
                onlyFixed: dom.onlyFixed.checked,
            }));
        } catch {
            // ignore
        }
    }

    function getBaseUrl() {
        if (dom.channel.value === 'bridge') {
            return dom.bridgeUrl.value.trim().replace(/\/+$/, '') || 'http://127.0.0.1:18765';
        }
        return '';
    }

    function updateChannelUI() {
        const isBridge = dom.channel.value === 'bridge';
        dom.bridgeGroup.style.display = isBridge ? 'flex' : 'none';
        dom.bridgeStatus.style.display = isBridge ? 'inline-block' : 'none';
        if (!isBridge) {
            dom.bridgeTip.style.display = 'none';
        }
    }

    function updateProtocolUI() {
        const proto = dom.protocol.value;
        if (proto === 'tcp_client') {
            dom.hostLabel.textContent = '设备 IP:';
            dom.host.placeholder = '192.168.1.100';
        } else {
            dom.hostLabel.textContent = '绑定 IP:';
            dom.host.placeholder = '0.0.0.0 (默认全部网卡)';
        }
    }

    function setError(msg) {
        if (!msg) {
            dom.errorBox.style.display = 'none';
            dom.errorBox.textContent = '';
            return;
        }
        dom.errorBox.textContent = msg;
        dom.errorBox.style.display = 'block';
    }

    function setBridgePill(text, cls) {
        dom.bridgeStatus.textContent = text;
        dom.bridgeStatus.className = 'gnss-status-pill ' + cls;
    }

    function setConnPill(connected, label) {
        state.connected = connected;
        dom.connStatus.textContent = label;
        dom.connStatus.className = 'gnss-status-pill ' + (connected ? 'pill-ok' : 'pill-idle');
        dom.connectBtn.disabled = connected;
        dom.disconnectBtn.disabled = !connected;
    }

    async function checkBridgeHealth() {
        if (dom.channel.value !== 'bridge') return true;
        setBridgePill('检测中...', 'pill-idle');
        try {
            const resp = await fetch(getBaseUrl() + '/api/gnss_stream/health', {
                method: 'GET',
                cache: 'no-store',
            });
            if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
            const data = await resp.json();
            if (!data.ok) throw new Error('响应异常');
            setBridgePill('本地桥接在线', 'pill-ok');
            dom.bridgeTip.style.display = 'none';
            return data;
        } catch {
            setBridgePill('桥接未启动', 'pill-warn');
            dom.bridgeTip.style.display = 'block';
            return null;
        }
    }

    async function apiRequest(path, options = {}) {
        const resp = await fetch(getBaseUrl() + path, {
            cache: 'no-store',
            ...options,
        });
        const data = await resp.json().catch(() => ({}));
        if (!resp.ok || data.error) {
            throw new Error(data.error || `请求失败 (${resp.status})`);
        }
        return data;
    }

    function syncStatusFromServer(data) {
        if (data.connected) {
            const protoMap = { tcp_client: 'TCP客户端', udp: 'UDP监听', tcp_server: 'TCP服务端' };
            const tag = protoMap[data.protocol] || data.protocol;
            setConnPill(true, `已连接 (${tag} ${data.host}:${data.port})`);
        } else {
            setConnPill(false, '未连接');
        }
        if (data.error) {
            setError(data.error);
        }
    }

    async function pollOnce() {
        if (!state.isOpen || state.paused || state.pollInFlight) return;
        state.pollInFlight = true;
        try {
            const data = await apiRequest(`/api/gnss_stream/poll?after_seq=${state.lastSeq}`);
            syncStatusFromServer(data);

            if (Array.isArray(data.items) && data.items.length > 0) {
                for (const item of data.items) {
                    if (item.seq > state.lastSeq) {
                        state.lastSeq = item.seq;
                    }
                    state.records.push(item);
                }
                if (state.records.length > 500) {
                    state.records.splice(0, state.records.length - 500);
                }
                renderTable();
                updatePreview();
            }
            dom.counter.textContent = `接收 ${state.records.length} 条`;
        } catch (err) {
            // 避免桥接未开启时刷屏覆盖有用信息
            if (dom.channel.value === 'bridge' && dom.bridgeStatus.textContent === '本地桥接在线') {
                setBridgePill('连接异常', 'pill-warn');
            }
        } finally {
            state.pollInFlight = false;
        }
    }

    function startPolling() {
        stopPolling();
        pollOnce();
        state.pollTimer = setInterval(pollOnce, 350);
    }

    function stopPolling() {
        if (state.pollTimer) {
            clearInterval(state.pollTimer);
            state.pollTimer = null;
        }
    }

    function getVisibleRecords() {
        const onlyValid = dom.onlyValid.checked;
        const onlyFixed = dom.onlyFixed.checked;
        return state.records.filter(r => {
            if (onlyFixed) return r.parsed && r.parsed.is_fixed;
            if (onlyValid) return Boolean(r.parsed);
            return true;
        });
    }

    function renderTable() {
        const visible = getVisibleRecords();
        if (visible.length === 0) {
            dom.tbody.innerHTML =
                '<tr><td colspan="8" class="hint" style="padding:20px;">暂无符合过滤条件的数据（等待接收或请取消过滤查看原始流）</td></tr>';
            return;
        }

        // 最新数据展示在顶部，便于观察实时刷新
        const ordered = visible.slice().reverse();
        const frag = document.createDocumentFragment();
        for (const rec of ordered) {
            const tr = document.createElement('tr');
            const p = rec.parsed;
            const checked = state.selectedSeqs.has(rec.seq);
            if (!p) tr.classList.add('gnss-row-raw');
            if (checked) tr.classList.add('gnss-row-selected');
            tr.dataset.seq = String(rec.seq);

            const badgeCls = p ? (p.is_fixed ? 'badge-kept' : 'badge-warn-soft') : 'badge-pending';
            const badgeText = p ? `${p.msg_type} · ${p.quality_label}` : '未解析报文';

            tr.innerHTML = `
                <td><input type="checkbox" ${checked ? 'checked' : ''} ${p ? '' : 'disabled'} data-row-seq="${rec.seq}"></td>
                <td>${escapeHtml(rec.timestamp)}</td>
                <td><span class="badge ${badgeCls}">${escapeHtml(badgeText)}</span></td>
                <td class="mono">${p ? p.lat.toFixed(9) : '-'}</td>
                <td class="mono">${p ? p.lon.toFixed(9) : '-'}</td>
                <td class="mono">${p ? p.alt.toFixed(4) : '-'}</td>
                <td class="mono">${p && p.undo !== null ? p.undo.toFixed(4) : '-'}</td>
                <td class="mono gnss-raw-cell" title="${escapeHtml(rec.raw)}">${escapeHtml(rec.raw)}</td>
            `;
            frag.appendChild(tr);
        }
        dom.tbody.innerHTML = '';
        dom.tbody.appendChild(frag);
    }

    function getSelectedRecords() {
        return state.records
            .filter(r => r.parsed && state.selectedSeqs.has(r.seq))
            .sort((a, b) => a.seq - b.seq);
    }

    function computeStats(selected) {
        const n = selected.length;
        let sumLat = 0, sumLon = 0, sumAlt = 0;
        let minLat = Infinity, maxLat = -Infinity;
        let minLon = Infinity, maxLon = -Infinity;
        let minAlt = Infinity, maxAlt = -Infinity;
        const undos = [];

        for (const r of selected) {
            const p = r.parsed;
            sumLat += p.lat;
            sumLon += p.lon;
            sumAlt += p.alt;
            if (p.lat < minLat) minLat = p.lat;
            if (p.lat > maxLat) maxLat = p.lat;
            if (p.lon < minLon) minLon = p.lon;
            if (p.lon > maxLon) maxLon = p.lon;
            if (p.alt < minAlt) minAlt = p.alt;
            if (p.alt > maxAlt) maxAlt = p.alt;
            if (p.undo !== null && p.undo !== undefined) undos.push(p.undo);
        }

        const meanLat = sumLat / n;
        const meanLon = sumLon / n;
        const meanAlt = sumAlt / n;
        const meanUndo = undos.length > 0
            ? undos.reduce((a, b) => a + b, 0) / undos.length
            : null;

        const dNorth = (maxLat - minLat) * 111320.0;
        const dEast = (maxLon - minLon) * 111320.0 * Math.cos(meanLat * Math.PI / 180.0);
        const dAlt = maxAlt - minAlt;
        const maxSpread = Math.max(dNorth, dEast, dAlt);

        return { meanLat, meanLon, meanAlt, meanUndo, maxSpread };
    }

    function updatePreview() {
        const selected = getSelectedRecords();
        if (selected.length === 0) {
            dom.applyBtn.disabled = true;
            dom.preview.textContent = state.mode === 'series'
                ? '请勾选多条轨迹点（将按时间顺序生成采集序列）'
                : '请勾选 1 条数据，或勾选多条自动求均值填入';
            return;
        }

        dom.applyBtn.disabled = false;
        const stats = computeStats(selected);
        const undoTxt = stats.meanUndo !== null ? `${stats.meanUndo.toFixed(4)}m` : '无';

        if (state.mode === 'series') {
            const fixedCount = selected.filter(r => r.parsed.is_fixed).length;
            dom.preview.innerHTML =
                `已选 <strong>${selected.length}</strong> 条轨迹点（其中固定解 ${fixedCount} 条），平均高程差 undo: <strong>${undoTxt}</strong>`;
            return;
        }

        const prefix = selected.length === 1 ? '已选 1 条' : `已选 ${selected.length} 条均值`;
        const spreadHtml = selected.length > 1
            ? ` <span class="${stats.maxSpread > 0.05 ? 'text-warn' : 'text-ok'}">（极差约 ${stats.maxSpread.toFixed(3)}m）</span>`
            : '';
        dom.preview.innerHTML =
            `<strong>${prefix}</strong>: B=${stats.meanLat.toFixed(9)}°, L=${stats.meanLon.toFixed(9)}°, H=${stats.meanAlt.toFixed(4)}m, undo=${undoTxt}${spreadHtml}`;
    }

    function updatePauseButton() {
        dom.togglePauseBtn.textContent = state.paused ? '继续读取' : '暂停刷新';
        dom.togglePauseBtn.classList.toggle('btn-primary-sm', !state.paused);
        dom.togglePauseBtn.classList.toggle('btn-warn-sm', state.paused);
    }

    // ===== 事件绑定 =====
    dom.channel.addEventListener('change', () => {
        updateChannelUI();
        saveSettings();
        if (dom.channel.value === 'bridge') {
            checkBridgeHealth();
        }
        if (state.isOpen) {
            state.lastSeq = 0;
            state.records = [];
            state.selectedSeqs.clear();
            renderTable();
            updatePreview();
            pollOnce();
        }
    });

    dom.bridgeUrl.addEventListener('change', saveSettings);
    dom.protocol.addEventListener('change', () => {
        updateProtocolUI();
        saveSettings();
    });
    dom.host.addEventListener('change', saveSettings);
    dom.port.addEventListener('change', saveSettings);
    dom.checkBridgeBtn.addEventListener('click', checkBridgeHealth);

    dom.connectBtn.addEventListener('click', async () => {
        setError('');
        saveSettings();
        try {
            if (dom.channel.value === 'bridge') {
                const ok = await checkBridgeHealth();
                if (!ok) {
                    throw new Error('本地桥接未启动，请先运行 gnss_bridge.py 或切换为“服务端直连”');
                }
            }
            const data = await apiRequest('/api/gnss_stream/connect', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({
                    protocol: dom.protocol.value,
                    host: dom.host.value.trim(),
                    port: Number(dom.port.value),
                }),
            });
            syncStatusFromServer(data);
            state.paused = false;
            updatePauseButton();
            startPolling();
        } catch (err) {
            setError(err.message);
        }
    });

    dom.disconnectBtn.addEventListener('click', async () => {
        setError('');
        try {
            const data = await apiRequest('/api/gnss_stream/disconnect', { method: 'POST' });
            syncStatusFromServer(data);
        } catch (err) {
            setError(err.message);
        }
    });

    dom.togglePauseBtn.addEventListener('click', () => {
        state.paused = !state.paused;
        updatePauseButton();
        if (!state.paused) {
            pollOnce();
        }
    });

    dom.clearBtn.addEventListener('click', async () => {
        state.records = [];
        state.selectedSeqs.clear();
        renderTable();
        updatePreview();
        dom.counter.textContent = '接收 0 条';
        try {
            await apiRequest('/api/gnss_stream/clear', { method: 'POST' });
        } catch {
            // ignore
        }
    });

    dom.onlyValid.addEventListener('change', () => { saveSettings(); renderTable(); });
    dom.onlyFixed.addEventListener('change', () => { saveSettings(); renderTable(); });

    dom.selectAllBtn.addEventListener('click', () => {
        for (const rec of getVisibleRecords()) {
            if (rec.parsed) state.selectedSeqs.add(rec.seq);
        }
        renderTable();
        updatePreview();
    });

    dom.unselectAllBtn.addEventListener('click', () => {
        state.selectedSeqs.clear();
        renderTable();
        updatePreview();
    });

    dom.tbody.addEventListener('click', (e) => {
        const tr = e.target.closest('tr[data-seq]');
        if (!tr) return;
        const seq = Number(tr.dataset.seq);
        const rec = state.records.find(r => r.seq === seq);
        if (!rec || !rec.parsed) return;

        if (e.target.matches('input[type="checkbox"]')) {
            if (e.target.checked) state.selectedSeqs.add(seq);
            else state.selectedSeqs.delete(seq);
        } else {
            if (state.selectedSeqs.has(seq)) state.selectedSeqs.delete(seq);
            else state.selectedSeqs.add(seq);
        }
        renderTable();
        updatePreview();
    });

    dom.applyBtn.addEventListener('click', () => {
        const selected = getSelectedRecords();
        if (selected.length === 0 || !state.onApply) return;
        const stats = computeStats(selected);
        const updateUndo = dom.updateUndo.checked;

        if (state.mode === 'series') {
            state.onApply({
                items: selected.map(r => r.parsed),
                meanUndo: stats.meanUndo,
                updateUndo,
            });
        } else {
            state.onApply({
                lat: stats.meanLat,
                lon: stats.meanLon,
                alt: stats.meanAlt,
                undo: stats.meanUndo,
                count: selected.length,
                updateUndo,
            });
        }
        close();
    });

    dom.closeBtn.addEventListener('click', close);
    dom.closeFooterBtn.addEventListener('click', close);
    dom.backdrop.addEventListener('click', (e) => {
        if (e.target === dom.backdrop) close();
    });

    function open(options = {}) {
        state.mode = options.mode === 'series' ? 'series' : 'point';
        state.onApply = options.onApply || null;
        state.isOpen = true;
        state.selectedSeqs.clear();
        state.paused = false;
        updatePauseButton();
        setError('');

        dom.title.textContent = options.targetLabel
            ? `串口 GNSS 读取 — ${options.targetLabel}`
            : '串口 GNSS 数据读取';
        dom.subtitle.textContent = state.mode === 'series'
            ? '连续接收多条报文，暂停后勾选需要保留的轨迹点生成测量序列'
            : '单选或勾选多条数据自动求均值，填入对应点的经纬度与海拔';

        dom.backdrop.style.display = 'flex';
        renderTable();
        updatePreview();

        if (dom.channel.value === 'bridge') {
            checkBridgeHealth().then(() => startPolling());
        } else {
            startPolling();
        }
    }

    function close() {
        state.isOpen = false;
        stopPolling();
        dom.backdrop.style.display = 'none';
    }

    function escapeHtml(str) {
        return String(str)
            .replace(/&/g, '&amp;')
            .replace(/</g, '&lt;')
            .replace(/>/g, '&gt;')
            .replace(/"/g, '&quot;');
    }

    loadSettings();
    window.GnssStreamModal = { open, close };
})();
