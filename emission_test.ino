/*
 * ESP32 Diesel Vehicle Emission Monitor
 * University Final Year Research Project
 *
 * Hardware:
 * - Sharp GP2Y1010AU0F Dust Sensor
 * - MQ-7 CO Sensor with 22k/10k voltage divider
 *
 * Connections:
 * Dust Sensor:
 * - Vout -> GPIO33 (D33)
 * - LED  -> GPIO23 (D23)
 *
 * MQ-7:
 * - AOUT -> GPIO35 (D35) via 22k/10k divider (22k from AOUT to D35, 10k from D35 to GND)
 */

#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>

// ========== SENSOR PIN DEFINITIONS ==========
#define DUST_SENSOR_LED_PIN   23
#define DUST_SENSOR_VOUT_PIN  33
#define CO_PIN                35

// Timing for dust sensor
#define SAMPLING_TIME     280
#define DELTA_TIME        40
#define SLEEP_TIME        9680

// Voltage divider values (Ohms)
static const float R_TOP    = 22000.0f; // 22k from MQ-7 AOUT to CO_PIN
static const float R_BOTTOM = 10000.0f; // 10k from CO_PIN to GND
static const int ADC_SAMPLES = 20;      // Multisampling for stability

// ========== NETWORK CONFIGURATION ==========
const char* ap_ssid = "Vehicle_Emission_Monitor1";
const char* ap_password = "";
const byte DNS_PORT = 53;

WebServer server(80);
DNSServer dns;
IPAddress apIP(192, 168, 4, 1);

// ========== SENSOR VARIABLES ==========
float dustDensity = 0;
float dustVoltage = 0;
float coVoltage = 0;    // Reconstructed Vin (mV)
float coPPM = 0;
float coBaseline = 0;   // Baseline Vin (mV)
int coRaw = 0;          // Raw ADC value for debugging

bool sensorsWarmedUp = false;
unsigned long warmUpStartTime = 0;
const unsigned long WARMUP_TIME = 60000; // 1 minute for MQ-7

unsigned long lastSensorRead = 0;
const unsigned long SENSOR_INTERVAL = 1000; // Read sensors every 1 second

// ========== HTML WEB PAGE ==========
const char webpage[] PROGMEM = R"=====(<!DOCTYPE html>
<html data-theme="dark">
<head>
  <meta charset="UTF-8"/>
  <meta name="viewport" content="width=device-width, initial-scale=1.0"/>
  <title>Diesel Vehicle Emission Monitor</title>
  <style>
    :root{
      --bg-gradient-start:#667eea; --bg-gradient-end:#764ba2;
      --card-bg:#ffffff; --text-primary:#333; --text-secondary:#666; --text-tertiary:#888;
      --border-color:#eee; --reading-bg:#f5f5f5; --sensor-info-bg:#f9f9f9;
      --shadow:rgba(0,0,0,.2); --shadow-light:rgba(0,0,0,.1);
      --accent:#667eea; --danger:#c62828; --warn:#f57f17; --success:#2e7d32;
      --series-pm:#7aa2ff; --series-co:#f2a517;
    }
    [data-theme="dark"]{
      --bg-gradient-start:#1a1a2e; --bg-gradient-end:#16213e;
      --card-bg:#0f3460; --text-primary:#e4e4e4; --text-secondary:#b8b8b8; --text-tertiary:#999;
      --border-color:#2a3f5f; --reading-bg:#1a2942; --sensor-info-bg:#1a2942;
      --shadow:rgba(0,0,0,.5); --shadow-light:rgba(0,0,0,.3);
      --accent:#7aa2ff; --series-pm:#7aa2ff; --series-co:#f2a517;
    }
    *{box-sizing:border-box;margin:0;padding:0}
    body{
      font-family:system-ui,-apple-system,Segoe UI,Roboto,Ubuntu,Arial;
      background:linear-gradient(135deg,var(--bg-gradient-start),var(--bg-gradient-end));
      min-height:100vh;padding:20px;
    }
    .container{max-width:1400px;margin:auto;width:100%}
    .header{
      background:var(--card-bg);padding:25px;border-radius:15px;box-shadow:0 10px 30px var(--shadow);
      margin-bottom:20px;text-align:center;position:relative;
    }
    .theme-toggle,.chart-settings-btn{
      position:absolute;top:20px;width:45px;height:45px;border-radius:50%;border:none;cursor:pointer;
      display:flex;align-items:center;justify-content:center;font-size:1.2em;background:var(--reading-bg);
      box-shadow:0 2px 8px var(--shadow-light);
    }
    .theme-toggle{right:20px}
    .chart-settings-btn{right:75px}
    .header h1{color:var(--accent);font-size:2em;margin-bottom:8px}
    .header p{color:var(--text-secondary)}
    .status-bar{
      background:var(--card-bg);padding:14px;border-radius:10px;box-shadow:0 6px 18px var(--shadow-light);
      margin-bottom:20px;display:flex;justify-content:space-between;align-items:center;
    }
    .status-indicator{display:flex;gap:10px;align-items:center}
    .status-dot{width:12px;height:12px;border-radius:50%;animation:pulse 2s infinite}
    .status-dot.warming{background:orange}.status-dot.ready{background:#00c853}
    @keyframes pulse{0%,100%{opacity:1}50%{opacity:.5}}
    .cards{display:grid;grid-template-columns:1fr;gap:20px}
    .card{
      background:var(--card-bg);padding:20px;border-radius:15px;box-shadow:0 10px 30px var(--shadow);position:relative;
    }

    /* Improved layout: readings on top, graph below full width */
    .readings-grid{display:grid;grid-template-columns:repeat(auto-fit, minmax(280px, 1fr));gap:16px;margin-bottom:20px}
    
    .big-display{
      text-align:center;padding:24px;background:linear-gradient(135deg,#667eea,#764ba2);
      border-radius:15px;color:#fff;
    }
    .big-display .label{opacity:.85;font-size:0.95em;margin-bottom:8px}
    .big-display .value{font-size:2.4em;font-weight:800;line-height:1.2}
    .unit{opacity:.95;font-size:0.9em;margin-top:4px}
    .badge{display:inline-block;margin-left:8px;padding:4px 10px;border-radius:20px;font-weight:700;font-size:.85em}
    .badge.good{background:#c8e6c9;color:#2e7d32}
    .badge.moderate{background:#fff9c4;color:#f57f17}
    .badge.poor{background:#ffcdd2;color:#c62828}

    .sensor-info{display:flex;justify-content:center;margin-top:12px}
    .sensor-info-item{background:var(--sensor-info-bg);border-radius:8px;padding:8px 14px}
    .sensor-info-label{font-size:.85em;color:var(--text-secondary)}
    .sensor-info-value{font-size:1.05em;font-weight:700;color:var(--accent)}

    /* Full width chart container */
    .chart-container{width:100%}
    .chart-wrap{
      background:var(--reading-bg);
      border:1px solid var(--border-color);
      border-radius:12px;
      padding:16px;
      width:100%;
    }
    .chart-head{display:flex;justify-content:space-between;align-items:center;margin-bottom:12px;flex-wrap:wrap;gap:10px}
    .chart-title{color:var(--text-primary);font-weight:600;font-size:1.1em}
    .chart-legend{display:flex;gap:16px;font-size:.9em;color:var(--text-secondary);flex-wrap:wrap}
    .lg-dot{display:inline-block;width:10px;height:10px;border-radius:50%;vertical-align:middle;margin-right:6px}
    .lg-pm{background:var(--series-pm)} .lg-co{background:var(--series-co)}
    
    .canvas-wrap{
      width:100%;
      position:relative;
      background:var(--card-bg);
      border-radius:8px;
      padding:8px;
    }
    canvas{width:100%;height:auto;display:block}

    /* Diagnosis strip */
    .diag-strip{
      margin-top:14px;display:flex;gap:10px;flex-wrap:wrap;justify-content:center;
      padding:12px;border-radius:10px;background:var(--sensor-info-bg);border:1px solid var(--border-color)
    }
    .diag-chip{
      font-weight:700;padding:8px 16px;border-radius:999px;border:1px solid transparent;font-size:0.95em
    }
    .chip-pass{background:#c8e6c9;color:var(--success);border-color:rgba(46,125,50,.25)}
    .chip-mod{background:#fff9c4;color:var(--warn);border-color:rgba(245,127,23,.25)}
    .chip-fail{background:#ffcdd2;color:var(--danger);border-color:rgba(198,40,40,.25)}

    /* Modal */
    .modal-backdrop{position:fixed;inset:0;background:rgba(0,0,0,.5);display:none;align-items:center;justify-content:center;z-index:9}
    .modal{background:var(--card-bg);border:1px solid var(--border-color);border-radius:12px;padding:20px;width:min(520px,92vw)}
    .modal h3{margin-bottom:12px;color:var(--text-primary)}
    .form-grid{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin-top:12px}
    .form-item label{font-size:.85em;color:var(--text-secondary);display:block;margin-bottom:6px}
    .form-item input{width:100%;padding:10px;border-radius:10px;border:1px solid var(--border-color);background:var(--reading-bg);color:var(--text-primary)}
    .modal-actions{display:flex;justify-content:flex-end;gap:10px;margin-top:16px}
    .btn{padding:10px 16px;border-radius:10px;border:1px solid var(--border-color);background:transparent;color:var(--text-primary);cursor:pointer;font-weight:700}
    .btn.primary{background:var(--accent);border-color:transparent;color:#fff}

    @media (max-width:768px){
      body{padding:12px}
      .theme-toggle,.chart-settings-btn{top:14px;width:40px;height:40px}
      .chart-settings-btn{right:68px}
      .header h1{font-size:1.5em;padding-right:90px}
      .readings-grid{grid-template-columns:1fr}
      .chart-head{flex-direction:column;align-items:flex-start}
      .big-display .value{font-size:2em}
    }
    @media (max-width:480px){
      .header h1{font-size:1.3em}
      .big-display{padding:18px}
      .big-display .value{font-size:1.8em}
      .chart-wrap{padding:12px}
      .form-grid{grid-template-columns:1fr}
    }
  </style>
</head>
<body>
  <div class="container">
    <div class="header">
      <button class="chart-settings-btn" onclick="openSettings()" title="Chart & Diagnosis Settings">⚙️</button>
      <button class="theme-toggle" onclick="toggleTheme()" title="Toggle Theme"><span id="themeIcon">☀️</span></button>
      <h1>🚗 Diesel Vehicle Emission Monitor</h1>
      <p>Real-time Air Quality & Emission Testing System</p>
    </div>

    <div class="status-bar">
      <div class="status-indicator"><div id="statusDot" class="status-dot"></div><span id="statusText">Initializing...</span></div>
      <div id="warmupTimer"></div>
    </div>

    <div class="cards">
      <div class="card">
        <!-- Readings at top -->
        <div class="readings-grid">
          <div>
            <div class="big-display">
              <div class="label">Dust Density (PM)</div>
              <div class="value" id="dustDensityBig">--</div>
              <div class="unit">µg/m³ <span id="dustBadgeBig" class="badge">--</span></div>
            </div>
          </div>
          <div>
            <div class="big-display">
              <div class="label">Carbon Monoxide</div>
              <div class="value" id="coPPMBig">--</div>
              <div class="unit">mg/m³ <span id="coBadgeBig" class="badge">--</span></div>
            </div>
          </div>
        </div>

        <!-- Full width chart below -->
        <div class="chart-container">
          <div class="chart-wrap">
            <div class="chart-head">
              <div class="chart-title">Live Emission Readings</div>
              <div class="chart-legend">
                <span><i class="lg-dot lg-pm"></i>PM Density (µg/m³, left axis)</span>
                <span><i class="lg-dot lg-co"></i>CO Level (mg/m³, right axis)</span>
              </div>
            </div>
            <div class="canvas-wrap">
              <canvas id="combinedChart"></canvas>
            </div>

            <div id="diagStrip" class="diag-strip">
              <span id="pmChip" class="diag-chip">PM: --</span>
              <span id="coChip" class="diag-chip">CO: --</span>
            </div>
          </div>
        </div>
      </div>

      <div class="card" style="padding:16px">
        <div style="display:flex;flex-wrap:wrap;gap:10px;justify-content:center;color:var(--text-secondary)">
          <div><b>Hardware:</b> ESP32</div><span style="opacity:.35">|</span>
          <div><b>Dust:</b> GP2Y1010AU0F</div><span style="opacity:.35">|</span>
          <div><b>Gas:</b> MQ-7</div><span style="opacity:.35">|</span>
          <div><b>Updated:</b> <span id="lastUpdate">--</span></div>
        </div>
        <div style="text-align:center;margin-top:6px;color:var(--text-tertiary);font-size:.9em">
          University Final Year Research Project © 2025 | Environmental Monitoring
        </div>
      </div>
    </div>
  </div>

  <!-- Settings Modal -->
  <div id="modalBackdrop" class="modal-backdrop">
    <div class="modal">
      <h3>Chart & Diagnosis Settings</h3>
      <div class="form-grid">
        <div class="form-item"><label>PM Good &lt; (µg/m³)</label><input id="pmGood" type="number" min="0" step="1"/></div>
        <div class="form-item"><label>PM Moderate &lt; (µg/m³)</label><input id="pmModerate" type="number" min="0" step="1"/></div>
        <div class="form-item"><label>CO Good &lt; (mg/m³)</label><input id="coGood" type="number" min="0" step="0.1"/></div>
        <div class="form-item"><label>CO Moderate &lt; (mg/m³)</label><input id="coModerate" type="number" min="0" step="0.1"/></div>
      </div>
      <div class="modal-actions">
        <button class="btn" onclick="closeSettings()">Cancel</button>
        <button class="btn primary" onclick="saveSettings()">Save</button>
      </div>
    </div>
  </div>

  <script>
    // ===== Theme =====
    let currentTheme='dark';
    document.documentElement.setAttribute('data-theme','dark');
    document.getElementById('themeIcon').textContent='☀️';
    function toggleTheme(){
      const html=document.documentElement, icon=document.getElementById('themeIcon');
      if(currentTheme==='dark'){html.setAttribute('data-theme','light');icon.textContent='🌙';currentTheme='light';}
      else{html.setAttribute('data-theme','dark');icon.textContent='☀️';currentTheme='dark';}
      drawCombined();
    }

    // ===== Settings (localStorage) =====
    const DEFAULTS={pmGood:50,pmModerate:100,coGood:10.3,coModerate:40.1};
    const G=(k)=>{const v=localStorage.getItem('emset_'+k);return v!==null?Number(v):DEFAULTS[k];};
    const S=(k,v)=>localStorage.setItem('emset_'+k,String(v));
    function openSettings(){
      ['pmGood','pmModerate','coGood','coModerate'].forEach(id=>{document.getElementById(id).value=G(id);});
      document.getElementById('modalBackdrop').style.display='flex';
    }
    function closeSettings(){document.getElementById('modalBackdrop').style.display='none';}
    function saveSettings(){
      S('pmGood',Number(document.getElementById('pmGood').value));
      S('pmModerate',Number(document.getElementById('pmModerate').value));
      S('coGood',Number(document.getElementById('coGood').value));
      S('coModerate',Number(document.getElementById('coModerate').value));
      closeSettings(); drawCombined();
    }
    document.getElementById('modalBackdrop').addEventListener('click',e=>{if(e.target.id==='modalBackdrop')closeSettings();});

    // ===== Data buffers =====
    const MAX_POINTS=120;
    const pmData=[]; const coData=[];

    // ===== Canvas + responsiveness =====
    const canvas=document.getElementById('combinedChart');
    const ctx=canvas.getContext('2d');
    const wrapper=document.querySelector('.canvas-wrap');

    function resizeCanvas(){
      const dpr = window.devicePixelRatio || 1;
      const cssWidth = wrapper.clientWidth - 16; // account for padding
      // Improved aspect ratio: 16:9 for better proportions
      const cssHeight = Math.max(300, Math.round(cssWidth * 9 / 16));
      canvas.style.width = cssWidth+'px';
      canvas.style.height = cssHeight+'px';
      canvas.width = Math.floor(cssWidth * dpr);
      canvas.height = Math.floor(cssHeight * dpr);
      ctx.setTransform(dpr,0,0,dpr,0,0);
      drawCombined();
    }

    if('ResizeObserver' in window){
      const ro = new ResizeObserver(resizeCanvas);
      ro.observe(wrapper);
    } else {
      window.addEventListener('resize', resizeCanvas);
    }

    // ===== Nice ticks =====
    function niceNum(range, round){
      const exp = Math.floor(Math.log10(range));
      const f = range / Math.pow(10, exp);
      let nf;
      if(round){
        if(f<1.5) nf=1;
        else if(f<3) nf=2;
        else if(f<7) nf=5;
        else nf=10;
      } else {
        if(f<=1) nf=1;
        else if(f<=2) nf=2;
        else if(f<=5) nf=5;
        else nf=10;
      }
      return nf * Math.pow(10, exp);
    }
    function niceAxis(min, max, ticksDesired=5){
      if(min===max){ min-=1; max+=1; }
      const range = niceNum(max-min, false);
      const tick = niceNum(range/(ticksDesired-1), true);
      const graphMin = Math.floor(min/tick)*tick;
      const graphMax = Math.ceil(max/tick)*tick;
      const ticks=[];
      for(let v=graphMin; v<=graphMax+1e-9; v+=tick) ticks.push(v);
      return {min:graphMin, max:graphMax, tick, ticks};
    }

    // ===== Chart drawing with improved proportions =====
    function drawCombined(){
      if(!canvas.width) resizeCanvas();

      // Adaptive padding based on canvas size
      const isMobile = canvas.clientWidth < 500;
      const P={
        l: isMobile ? 50 : 65,
        r: isMobile ? 50 : 65,
        t: isMobile ? 20 : 25,
        b: isMobile ? 45 : 50
      };
      
      const W=canvas.clientWidth - P.l - P.r;
      const H=canvas.clientHeight - P.t - P.b;
      const X0=P.l, Y0=canvas.clientHeight - P.b;

      ctx.clearRect(0,0,canvas.clientWidth,canvas.clientHeight);

      const pmMinMax = pmData.length? {min:Math.min(...pmData), max:Math.max(...pmData)} : {min:0,max:1};
      const coMinMax = coData.length? {min:Math.min(...coData), max:Math.max(...coData)} : {min:0,max:1};

      const yPM = niceAxis(pmMinMax.min, pmMinMax.max, 6);
      const yCO = niceAxis(coMinMax.min, coMinMax.max, 6);

      const n = Math.max(pmData.length, coData.length);
      const xTicksDesired = isMobile ? 4 : 6;
      const xTickStep = Math.max(1, Math.round(n / Math.max(1, xTicksDesired-1)));
      const xTo = i => X0 + (n<=1?0:(i/(n-1))*W);

      const yToPM = v => Y0 - ((v - yPM.min)/(yPM.max - yPM.min))*H;
      const yToCO = v => Y0 - ((v - yCO.min)/(yCO.max - yCO.min))*H;

      // Enhanced grid
      ctx.save();
      ctx.strokeStyle='rgba(150,150,150,0.15)'; 
      ctx.lineWidth=1;
      yPM.ticks.forEach(tv=>{
        const y=yToPM(tv);
        ctx.beginPath(); ctx.moveTo(X0,y); ctx.lineTo(X0+W,y); ctx.stroke();
      });
      for(let i=0;i<n;i+=xTickStep){
        const x=xTo(i);
        ctx.beginPath(); ctx.moveTo(x,Y0); ctx.lineTo(x, Y0-H); ctx.stroke();
      }
      ctx.restore();

      // Axes with better visibility
      ctx.save();
      ctx.strokeStyle='rgba(180,180,180,0.9)'; 
      ctx.lineWidth=1.5;
      // Left axis
      ctx.beginPath(); 
      ctx.moveTo(X0,Y0); 
      ctx.lineTo(X0,Y0-H); 
      ctx.stroke();
      // Bottom axis
      ctx.beginPath();
      ctx.moveTo(X0,Y0); 
      ctx.lineTo(X0+W,Y0); 
      ctx.stroke();
      // Right axis
      ctx.beginPath(); 
      ctx.moveTo(X0+W,Y0); 
      ctx.lineTo(X0+W,Y0-H); 
      ctx.stroke();
      ctx.restore();

      // Labels with adaptive font size
      ctx.save();
      const txtSec = getComputedStyle(document.documentElement).getPropertyValue('--text-secondary')||'#666';
      ctx.fillStyle = txtSec;
      const fontSize = isMobile ? 11 : 13;
      ctx.font=fontSize+'px system-ui';
      
      // X-axis label
      ctx.textAlign='center'; ctx.textBaseline='alphabetic';
      ctx.fillText('Time (seconds)', X0+W/2, canvas.clientHeight-8);

      // Y-axis labels (rotated)
      ctx.save(); 
      ctx.translate(14, P.t+H/2); 
      ctx.rotate(-Math.PI/2);
      ctx.textAlign='center'; 
      ctx.textBaseline='middle'; 
      ctx.fillText('PM (µg/m³)', 0, 0); 
      ctx.restore();

      ctx.save(); 
      ctx.translate(canvas.clientWidth-14, P.t+H/2); 
      ctx.rotate(Math.PI/2);
      ctx.textAlign='center'; 
      ctx.textBaseline='middle'; 
      ctx.fillText('CO (mg/m³)', 0, 0); 
      ctx.restore();

      // Tick labels
      ctx.font=(fontSize-1)+'px system-ui';
      ctx.textAlign='right'; ctx.textBaseline='middle';
      yPM.ticks.forEach(tv=>{
        const y=yToPM(tv);
        ctx.fillText(tv.toFixed(0), X0-6, y);
      });

      ctx.textAlign='left';
      yCO.ticks.forEach(tv=>{
        const y=yToCO(tv);
        ctx.fillText(tv.toFixed(0), X0+W+6, y);
      });

      ctx.textAlign='center'; ctx.textBaseline='top';
      for(let i=0;i<n;i+=xTickStep){
        const x=xTo(i);
        ctx.fillText(String(i), x, Y0+6);
      }

      // Plot lines with improved styling
      const colorPM=getComputedStyle(document.documentElement).getPropertyValue('--series-pm')||'#7aa2ff';
      const colorCO=getComputedStyle(document.documentElement).getPropertyValue('--series-co')||'#f2a517';

      function strokeSeries(arr, yMap, color){
        if(arr.length<2) return;
        
        // Draw line
        ctx.save(); 
        ctx.lineWidth=2.5; 
        ctx.strokeStyle=color; 
        ctx.lineJoin='round';
        ctx.lineCap='round';
        ctx.beginPath();
        arr.forEach((v,i)=>{ 
          const x=xTo(i), y=yMap(v); 
          if(i===0) ctx.moveTo(x,y); 
          else ctx.lineTo(x,y); 
        });
        ctx.stroke(); 
        ctx.restore();

        // Draw points for recent values
        ctx.save(); 
        ctx.fillStyle=color; 
        for(let i=Math.max(0,arr.length-5); i<arr.length; i++){
          const x=xTo(i), y=yMap(arr[i]);
          ctx.beginPath(); 
          ctx.arc(x,y,3.5,0,Math.PI*2); 
          ctx.fill();
        }
        ctx.restore();
      }

      strokeSeries(pmData, yToPM, colorPM);
      strokeSeries(coData, yToCO, colorCO);
    }

    // ===== Diagnosis helpers =====
    const classify=(v,good,mod)=> v<good?['PASS','chip-pass'] : v<mod?['MODERATE','chip-mod'] : ['FAIL','chip-fail'];

    // ===== CO Conversion =====
    function ppmToMgM3(ppm) {
      return ppm * (28.01 / 24.45);
    }

    // ===== Data fetch loop =====
    function updateData(){
      fetch('/data').then(r=>r.json()).then(d=>{
        const dot=document.getElementById('statusDot'), st=document.getElementById('statusText'), wt=document.getElementById('warmupTimer');
        if(d.warmedUp){ dot.className='status-dot ready'; st.textContent='Sensors Ready'; wt.textContent=''; }
        else{ dot.className='status-dot warming'; st.textContent='Warming Up...'; wt.textContent=`${d.warmupTime} seconds remaining`; }

        document.getElementById('dustDensityBig').textContent=Number(d.dustDensity).toFixed(1);
        const pmGood=G('pmGood'), pmMod=G('pmModerate');
        const pmBadge=document.getElementById('dustBadgeBig');
        if(d.dustDensity<pmGood){ pmBadge.textContent='GOOD'; pmBadge.className='badge good'; }
        else if(d.dustDensity<pmMod){ pmBadge.textContent='MODERATE'; pmBadge.className='badge moderate'; }
        else { pmBadge.textContent='POOR'; pmBadge.className='badge poor'; }

        const coBadge=document.getElementById('coBadgeBig'), coPPM=document.getElementById('coPPMBig');
        const coGood=G('coGood'), coMod=G('coModerate');
        if(d.warmedUp){
          const coMgM3 = ppmToMgM3(Number(d.coPPM));
          coPPM.textContent=coMgM3.toFixed(2);
          if(coMgM3<coGood){ coBadge.textContent='GOOD'; coBadge.className='badge good'; }
          else if(coMgM3<coMod){ coBadge.textContent='MODERATE'; coBadge.className='badge moderate'; }
          else { coBadge.textContent='POOR'; coBadge.className='badge poor'; }
        }else{ coPPM.textContent='--'; coBadge.textContent='--'; coBadge.className='badge'; }

        pmData.push(Number(d.dustDensity)); if(pmData.length>MAX_POINTS) pmData.shift();
        if(d.warmedUp){ coData.push(ppmToMgM3(Number(d.coPPM))); if(coData.length>MAX_POINTS) coData.shift(); }

        drawCombined();

        const [pmLabel,pmCls]=classify(Number(d.dustDensity), pmGood, pmMod);
        const pmChip=document.getElementById('pmChip'); pmChip.textContent=`PM: ${pmLabel}`; pmChip.className='diag-chip '+pmCls;
        const coChip=document.getElementById('coChip');
        if(d.warmedUp){ 
          const coMgM3 = ppmToMgM3(Number(d.coPPM)); 
          const [coLabel,coCls]=classify(coMgM3, coGood, coMod); 
          coChip.textContent=`CO: ${coLabel}`; 
          coChip.className='diag-chip '+coCls; 
        }
        else { coChip.textContent='CO: WARMUP'; coChip.className='diag-chip'; }

        const now=new Date(); document.getElementById('lastUpdate').textContent = now.toLocaleDateString()+' '+now.toLocaleTimeString();
      }).catch(console.error);
    }

    resizeCanvas();
    setInterval(updateData,1000);
    updateData();
  </script>
</body>
</html>)=====";


// ========== ANALOG READING FUNCTIONS ==========
uint32_t readPinMilliVolts(int pin) {
  (void)analogRead(pin);
  delayMicroseconds(100);
  uint32_t mv = analogReadMilliVolts(pin);
  return mv;
}

uint32_t readAveragedMilliVolts(int pin, int samples) {
  uint64_t acc = 0;
  for (int i = 0; i < samples; i++) {
    acc += readPinMilliVolts(pin);
    delay(2);
  }
  return (uint32_t)(acc / samples);
}

// ========== SENSOR FUNCTIONS ==========
void readDustSensor() {
  digitalWrite(DUST_SENSOR_LED_PIN, LOW);
  delayMicroseconds(SAMPLING_TIME);
  int voMeasured = analogRead(DUST_SENSOR_VOUT_PIN);
  delayMicroseconds(DELTA_TIME);
  digitalWrite(DUST_SENSOR_LED_PIN, HIGH);
  delayMicroseconds(SLEEP_TIME);

  dustVoltage = voMeasured * (3.3 / 4095.0);
  dustDensity = (0.17 * dustVoltage - 0.1) * 1000;
  if (dustDensity < 0) dustDensity = 0;
}

void readGasSensor() {
  coRaw = analogRead(CO_PIN);
  uint32_t mv_pin = readAveragedMilliVolts(CO_PIN, ADC_SAMPLES);
  const float scale = (R_TOP + R_BOTTOM) / R_BOTTOM;
  coVoltage = (float)mv_pin * scale;

  if (sensorsWarmedUp) {
    coPPM = calculateCOPPM(coVoltage / 1000.0f);
  }
}

void calibrateGasSensor() {
  Serial.println("Calibrating MQ-7 sensor (clean air baseline)...");
  long coSum = 0;
  int samples = 50;
  for (int i = 0; i < samples; i++) {
    coSum += readAveragedMilliVolts(CO_PIN, ADC_SAMPLES);
    delay(100);
  }
  const float scale = (R_TOP + R_BOTTOM) / R_BOTTOM;
  coBaseline = ((float)coSum / samples) * scale;
  Serial.print("CO Baseline: "); Serial.print(coBaseline / 1000.0f, 3); Serial.println(" V");
}

float calculateCOPPM(float vin_V) {
  float RL = 10.0;
  float rs = ((5.0 * RL) / vin_V) - RL;
  float ratio = rs / (coBaseline * RL / 5000.0);
  float ppm = 100.0 * pow(ratio, -1.5);
  if (ppm < 0) ppm = 0;
  return ppm;
}

// ========== WEB SERVER HANDLERS ==========
void handleRoot() { server.send_P(200, "text/html", webpage); }

void handleData() {
  String json = "{";
  json += "\"dustDensity\":" + String(dustDensity, 1) + ",";
  json += "\"dustVoltage\":" + String(dustVoltage, 2) + ",";
  json += "\"coPPM\":" + String(coPPM, 2) + ",";
  json += "\"coVoltage\":" + String(coVoltage / 1000.0f, 2) + ",";
  json += "\"coRaw\":" + String(coRaw) + ",";
  json += "\"warmedUp\":" + String(sensorsWarmedUp ? "true" : "false") + ",";

  unsigned long remainingTime = 0;
  if (!sensorsWarmedUp && (millis() - warmUpStartTime < WARMUP_TIME)) {
    remainingTime = (WARMUP_TIME - (millis() - warmUpStartTime)) / 1000;
  }
  json += "\"warmupTime\":" + String(remainingTime);
  json += "}";

  server.send(200, "application/json", json);
}

// ========== SETUP ==========
void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(DUST_SENSOR_LED_PIN, OUTPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(CO_PIN, ADC_11db);

  Serial.println("\n=======================================");
  Serial.println("ESP32 Diesel Vehicle Emission Monitor");
  Serial.println("=======================================");
  Serial.println("Dust Sensor: Sharp GP2Y1010AU0F");
  Serial.println("Gas Sensor: MQ-7 (CO) with 22k/10k divider");
  Serial.println("=======================================\n");

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(apIP, apIP, IPAddress(255,255,255,0));
  WiFi.softAP(ap_ssid, ap_password);

  Serial.println("✓ Access Point Started!");
  Serial.print("   SSID: "); Serial.println(ap_ssid);
  Serial.print("   Password: "); Serial.println(ap_password);
  Serial.print("   IP Address: "); Serial.println(WiFi.softAPIP());

  dns.start(DNS_PORT, "*", apIP);
  Serial.println("✓ Captive Portal DNS started");

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.onNotFound([](){
    server.sendHeader("Location", "http://192.168.4.1", true);
    server.send(302, "text/plain", "");
  });
  server.begin();
  Serial.println("✓ Web server started");
  Serial.println("\n📱 Connect to WiFi and navigate to: http://192.168.4.1");
  Serial.println("   Or just connect - captive portal will auto-open!");
  Serial.println("=======================================\n");

  Serial.println("⚠️ MQ-7 sensor warming up (1 minute)...");
  warmUpStartTime = millis();
}

// ========== MAIN LOOP ==========
void loop() {
  dns.processNextRequest();
  server.handleClient();

  if (millis() - lastSensorRead >= SENSOR_INTERVAL) {
    lastSensorRead = millis();

    if (!sensorsWarmedUp && (millis() - warmUpStartTime >= WARMUP_TIME)) {
      calibrateGasSensor();
      sensorsWarmedUp = true;
      Serial.println("\n✓ Sensors warmed up and calibrated!");
      Serial.println("✓ Starting measurements...\n");
    }

    readDustSensor();
    readGasSensor();

    if (sensorsWarmedUp) {
      Serial.print("Dust: ");
      Serial.print(dustDensity, 1);
      Serial.print(" µg/m³ | CO: ");
      Serial.print(coPPM, 2);
      Serial.print(" ppm | CO Raw: ");
      Serial.print(coRaw);
      Serial.print(" | CO Vin: ");
      Serial.print(coVoltage / 1000.0f, 3);
      Serial.println(" V");
    } else {
      unsigned long remainingTime = (WARMUP_TIME - (millis() - warmUpStartTime)) / 1000;
      Serial.print("Dust: ");
      Serial.print(dustDensity, 1);
      Serial.print(" µg/m³ | CO sensor warming up: ");
      Serial.print(remainingTime);
      Serial.println(" sec remaining");
    }
  }
}