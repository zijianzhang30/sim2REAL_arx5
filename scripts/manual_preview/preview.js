'use strict';
(() => {
  const readout = $('sim-gap'), source = $('sim-source');
  const buttons = [$('load-snapshot'), $('load-reference')];
  let loading = false, revision = 0;
  function renderPreview(data) {
    if (data.simulation !== true) throw Error('模型来源不符');
    const check = data.check, own = check.self_m;
    const mm = v => (v >= .05 ? '≥50' : (v * 1000).toFixed(1))+' mm';
    readout.textContent = '模拟净空　左 '+mm(own.left)+'　右 '+mm(own.right);
    readout.dataset.alert = String(!check.clear);
    source.textContent = '起点为'+data.source+'　·　'+(check.clear?'未发现模型干涉':'模型干涉预警')+'，不含桌面和线缆';
  }
  async function refresh() {
    const id = revision;
    try {
      if(!loading && !document.hidden) {
        const r = await fetch('/api/preview',{signal:AbortSignal.timeout(2000)});
        const data = await r.json();
        if (id === revision) renderPreview(data);
      }
    } catch {
      readout.textContent = '模拟状态不可用';
      source.textContent = '';
    } finally { setTimeout(refresh,500); }
  }
  async function load(kind) {
    if (state?.enabled || inFlightCommands) return toast('请先暂停模拟，再载入姿态');
    loading = true; revision++;
    buttons.forEach(b => b.disabled = true);
    try {
      const r = await fetch('/api/preview/load',{method:'POST',headers:{'Content-Type':'application/json','X-Control-Token':token},body:JSON.stringify({source:kind}),signal:AbortSignal.timeout(5000)});
      const reply = await r.json();
      if (!r.ok) throw Error(reply.error || '未能载入姿态');
      dirty.clear(); gripDirty=false;
      renderPreview(reply);
      await cycle();
    } catch(e) { toast('载入失败 '+e.message); }
    finally { loading=false; buttons.forEach(b=>b.disabled=false); }
  }
  buttons[0].onclick=()=>load('snapshot');
  buttons[1].onclick=()=>load('reference');
  refresh();
})();
