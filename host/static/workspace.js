'use strict';
const StudioLayout = (() => {
  const byId = id => document.getElementById(id);
  const modes = ['run', 'results', 'setup'];
  const remembered = new URLSearchParams(location.search).get('panel');
  let mode = modes.includes(remembered) ? remembered : 'run';
  let previousRun = '', previouslyActive = false, previousAnalysis = null, chosenView = Boolean(remembered);
  const pagers = new Map();
  const facts = new Set(['servo_id','uid','run_id','source','selected_pwm','selected_segment']);
  const factLabels = {
    worst_feedback_gap_deg: 'Feedback return gap',
    mechanical_repeatability: 'Mechanical repeatability',
    settled_medians_from_above: 'Median by pair, from above',
    settled_medians_from_below: 'Median by pair, from below',
    settled_range_from_above: 'Range, from above',
    settled_range_from_below: 'Range, from below',
    corrected_folds_improving_both_directions: 'Replay folds improved both ways',
    recorded_pwm_levels: 'Recorded PWM levels',
    motor_model: 'Motor model'
  };

  function stageLabel(value) {
    const names={sequence:'Calibration sequence',drive:'Motor response',rotor:'Rotor compensation',returns:'Bidirectional returns',recenter:'Return to center'};
    let m=/^returns-(\d+)-(\d+)$/.exec(value);
    if(m)return 'Pair '+m[1]+' · leg '+m[2];
    m=/^rotor-(\d+)-(\d+)$/.exec(value);
    if(m)return 'Rotor pass '+m[1]+' · leg '+m[2];
    m=/^compare-(\d+)-(active|candidate)-(\d+)$/.exec(value);
    if(m)return (m[2]==='active'?'Stored':'Candidate')+' profile · pass '+m[1]+' · leg '+m[3];
    m=/^drive-(\d+)-(\d+)(?:-attempt-(\d+))?$/.exec(value);
    if(m)return 'Motor response · PWM '+m[2]+' · repeat '+m[1]+(m[3] && m[3]!=='1'?' · attempt '+m[3]:'');
    return names[value] || value || '';
  }

  function describeSegments(text) {
    return text.replace(/\b(?:returns-\d+-\d+|rotor-\d+-\d+|compare-\d+-(?:active|candidate)-\d+|drive-\d+-\d+(?:-attempt-\d+)?)\b/g, stageLabel);
  }

  function viewChanged() {
    window.scrollTo(0,0);
    const main = document.querySelector('main');
    main.scrollTop = 0;
    document.dispatchEvent(new Event('studio-view-changed'));
  }

  function selectMode(next, user=false) {
    const changed = next !== mode;
    mode = next;
    if (user) chosenView = true;
    for (const name of modes) {
      const selected = name === mode;
      const tab = byId('cal-tab-' + name);
      tab.setAttribute('aria-selected', selected);
      tab.tabIndex = selected ? 0 : -1;
      byId('cal-' + name + '-view').hidden = !selected;
    }
    byId('run-controls').hidden = mode !== 'run';
    if (changed || user) viewChanged();
  }

  function redraw() {
    if (typeof state !== 'undefined' && state) render();
  }

  function selectSetup() {
    const picker = byId('setup-section');
    for (const option of picker.options) {
      const panel=byId(option.value);
      panel.classList.toggle('subpanel-off', option.value !== picker.value);
      const heading=panel.querySelector(':scope > h3, :scope > .card-head h3');
      if(heading && heading.textContent.trim()===option.text)heading.classList.add('visually-hidden');
    }
  }

  function init() {
    for (const [i,name] of modes.entries()) {
      const tab = byId('cal-tab-' + name);
      tab.onclick = () => { selectMode(name,true); redraw(); };
      tab.onkeydown = event => {
        const at = {ArrowLeft:(i+2)%3, ArrowRight:(i+1)%3, Home:0, End:2}[event.key];
        if (at === undefined) return;
        event.preventDefault();
        const to = byId('cal-tab-' + modes[at]);
        if (!to.disabled) { to.click(); to.focus(); }
      };
    }
    byId('setup-section').onchange = () => { selectSetup(); viewChanged(); redraw(); };
    byId('register-query').oninput = () => {
      byId('register-scroll').scrollTop = 0;
      compactTables();
    };
    for (const id of ['analysis-plot-choice','live-plot-choice']) byId(id).onchange = redraw;
    for (const btn of byId('firmware-options').querySelectorAll('button')) btn.onclick = () => {
      for (const b of byId('firmware-options').querySelectorAll('button')) {
        const selected = b === btn;
        b.setAttribute('aria-pressed', selected);
        byId(b.dataset.firmware).hidden = !selected;
      }
      viewChanged();
    };
    selectMode(mode);
    selectSetup();
  }

  function paginate(id, items, pageSize, noun) {
    const bar = byId(id);
    let pager = pagers.get(id);
    if (!pager) {
      const previous=document.createElement('button'), next=document.createElement('button'), count=document.createElement('span');
      previous.type=next.type='button';
      previous.className=next.className='outline';
      previous.textContent='Previous'; next.textContent='Next';
      previous.setAttribute('aria-label','Previous '+noun); next.setAttribute('aria-label','Next '+noun);
      count.setAttribute('aria-live','polite');
      pager = {index:0,previous,next,count};
      previous.onclick=()=>{pager.index--; redraw();};
      next.onclick=()=>{pager.index++; redraw();};
      bar.replaceChildren(previous,count,next);
      pagers.set(id,pager);
    }
    const pages = Math.ceil(items.length/pageSize);
    pager.index = Math.max(0,Math.min(pager.index,pages-1));
    const start = pager.index*pageSize;
    items.forEach((group,i) => { for (const el of group) el.hidden=i<start || i>=start+pageSize; });
    bar.hidden = pages < 2;
    if (!bar.hidden) {
      const label=(start+1)+'–'+Math.min(start+pageSize,items.length)+' of '+items.length;
      if(pager.count.textContent!==label)pager.count.textContent=label;
      pager.previous.disabled=pager.index===0; pager.next.disabled=pager.index===pages-1;
    }
  }

  function definitionItems(id) {
    return [...byId(id).querySelectorAll('dt')].map(dt=>[dt,dt.nextElementSibling]);
  }

  function compactTables() {
    if (!byId('control').hidden) {
      const query=byId('register-query').value.trim().toLowerCase();
      const rows=[...byId('register-table').tBodies[0].rows];
      for (const row of rows) {
        row.hidden = ![row.cells[0],row.cells[1]].some(c => c.textContent.toLowerCase().includes(query));
      }
      byId('register-empty').hidden = !rows.length || rows.some(row => !row.hidden);
    }
    if (!byId('devices').hidden) {
      paginate('device-pages',definitionItems('device-detail'),10,'device details');
      paginate('inventory-pages',[...byId('inventory').children].map(b=>[b]),6,'servos');
    }
  }

  function update(cal,analysis,active) {
    compactTables();
    if(byId('calibration').hidden)return;
    const analysisId = analysis?.archive?.run_id || analysis?.run_id || '';
    if(active && (!previouslyActive || cal.run_id!==previousRun)) {
      chosenView=false; selectMode('run');
    } else if(!active && previouslyActive) {
      chosenView=false; selectMode('results');
    } else if(!active && analysisId && analysisId!==previousAnalysis && (previousAnalysis!==null || !chosenView)) {
      selectMode('results');
    }
    if(analysisId!==previousAnalysis) {
      byId('analysis-plot-choice').dataset.structure='';
      const p=pagers.get('fact-pages'); if(p)p.index=0;
    }
    previousAnalysis=analysisId; previousRun=cal.run_id; previouslyActive=active;
    const live=Boolean(active && cal.live_plot?.points?.length);
    byId('live-empty').hidden=live;
    byId('live-tools').hidden=!live;
    byId('cal-tab-results').disabled=active;
    byId('cal-tab-setup').disabled=active;
    for(const option of byId('setup-section').options) {
      if(['profile-box','tuning-box'].includes(option.value))option.disabled=byId(option.value).hidden;
    }
    if(byId('setup-section').selectedOptions[0]?.disabled) {
      byId('setup-section').value='hardware-setup';selectSetup();
    }
  }

  function showFacts(archive,source) {
    if(archive && source!=='live' && !byId('calibration').hidden && mode==='results') {
      byId('source').textContent='Saved recording';
    }
    const pairs=definitionItems('analysis-summary');
    const hasMotorModel=pairs.some(([term])=>(term.dataset.metric || term.textContent.trim().replaceAll(' ','_'))==='motor_model');
    const items=pairs.filter(([term,description])=>{
      const key=term.dataset.metric || term.textContent.trim().replaceAll(' ','_');
      term.dataset.metric=key;
      const value=description.textContent.trim();
      const omit=facts.has(key) || key.endsWith('_crc') || (key==='run_outcome' && value==='completed')
        || (key==='decision' && (value==='Measurements saved' || (hasMotorModel && value==='math domain error')));
      if(omit)term.hidden=description.hidden=true;
      else {
        const label=factLabels[key] || key[0].toUpperCase()+key.slice(1).replaceAll('_',' ');
        if(term.textContent!==label)term.textContent=label;
        if(key==='worst_feedback_gap_deg' && value!=='' && Number.isFinite(Number(value)))
          description.textContent=Number(value).toLocaleString('en-US',{maximumFractionDigits:5})+'°';
      }
      return !omit;
    });
    items.sort(([a],[b])=>Number(a.dataset.metric.startsWith('settled_range_'))-Number(b.dataset.metric.startsWith('settled_range_')));
    byId('result-facts').hidden = !items.length && byId('save-analysis').hidden;
    paginate('fact-pages',items,4,'result details');
  }

  function plot(container,plots) {
    const live=container.id==='live-plots';
    const pick=byId(live?'live-plot-choice':'analysis-plot-choice');
    const titles=JSON.stringify(plots.map(p=>p.title));
    if(pick.dataset.structure!==titles) {
      const oldTitle=pick.dataset.structure ? pick.selectedOptions[0]?.textContent : null;
      pick.replaceChildren(...plots.map((p,i)=>new Option(p.title,String(i))));
      const found=plots.findIndex(p=>p.title===oldTitle);
      if(plots.length)pick.selectedIndex=Math.max(0,found);
      pick.dataset.structure=titles;
    }
    if(!live)byId('analysis-choice-label').hidden=plots.length<2;
    return plots.length ? [plots[Math.max(0,pick.selectedIndex)]] : [];
  }

  document.addEventListener('DOMContentLoaded',init);
  return {viewChanged, update, plot, showFacts, stageLabel, describeSegments};
})();
