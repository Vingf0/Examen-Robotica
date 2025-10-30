/* ============================
   Parámetros del robot
============================ */
const L1 = 12.0;      // cm
const L2 = 12.0;      // cm
const TOOL = 2.0;     // cm (pinza; longitud adicional a la 2a barra)
const HOME_X = 14.0;  // cm  (0.14 m)
const HOME_Y = 14.0;  // cm
const DT_SAMPLE = 0.02; // s para muestreo de trayectorias
/* ============================
   Estado y elementos del DOM
============================ */
const cvs = document.getElementById('robotCanvas');
const ctx = cvs.getContext('2d');

const plotQ1 = document.getElementById('plotQ1').getContext('2d');
const plotQ2 = document.getElementById('plotQ2').getContext('2d');

const elXd = document.getElementById('xd');
const elYd = document.getElementById('yd');
const elBranch = document.getElementById('branch');
const elAnimate = document.getElementById('animate');
const elTi = document.getElementById('ti');
const elTf = document.getElementById('tf');

const btnMove = document.getElementById('btnMove');
const btnHome = document.getElementById('btnHome');
const btnClear = document.getElementById('btnClear');
const btnRecalc = document.getElementById('btnRecalc');

/* Estado del robot */
let q1 = Math.PI/2;    // rad
let q2 = 0;            // rad
let tcp = fk(q1, q2);  // {x,y}
let cartPath = [];     // puntos (x,y) punteados acumulados
let lastTrajectory = {t:[], q1:[], q2:[], x:[], y:[]};

/* ============================
   Utilidades matemáticas
============================ */
function clamp(v, lo, hi){ return Math.max(lo, Math.min(hi, v)); }
function lerp(a,b,t){ return a + (b-a)*t; }

/* Quintica: condiciones (p0,v0,a0) -> (pf,vf,af) en [0, T] */
function quintic(p0, v0, a0, pf, vf, af, T){
  // Coeficientes para s = t/T: p(s) = a0 + a1 s + a2 s^2 + a3 s^3 + a4 s^4 + a5 s^5
  // Construcción estándar asegurando continuidad hasta 2ª derivada.
  const a0c = p0;
  const a1c = v0*T;
  const a2c = 0.5*a0*T*T;

  const dpf = pf - (a0c + a1c + a2c);
  const dvf = vf*T - (a1c + 2*a2c);
  const daf = 0.5*af*T*T - (a2c);

  const a3c = 10*dpf - 4*dvf + 0.5*daf*1;    // deducidos de sistema lineal clásico
  const a4c = -15*dpf + 7*dvf - daf;
  const a5c = 6*dpf - 3*dvf + 0.5*daf;

  return function(t){
    const s = clamp(t/T, 0, 1);
    const s2=s*s, s3=s2*s, s4=s3*s, s5=s4*s;
    const p = a0c + a1c*s + a2c*s2 + a3c*s3 + a4c*s4 + a5c*s5;
    // Derivadas en tiempo real (dp/dt) = (dp/ds)*(ds/dt) = (1/T)*dp/ds
    const dpds = a1c + 2*a2c*s + 3*a3c*s2 + 4*a4c*s3 + 5*a5c*s4;
    const v = dpds / T;
    return {p, v};
  };
}

/* ============================
   Cinemática directa (con pinza)
   Nota: el TCP está a TOOL cm después del segundo eslabón.
============================ */
function fk(q1, q2){
  const xw = L1*Math.cos(q1) + L2*Math.cos(q1+q2);
  const yw = L1*Math.sin(q1) + L2*Math.sin(q1+q2);
  // Extiende la pinza en la misma dirección del eslabón 2
  const x = xw + TOOL*Math.cos(q1+q2);
  const y = yw + TOOL*Math.sin(q1+q2);
  return {x, y};
}

/* Cinemática inversa al TCP:
   Dado (x,y), calcula q1,q2 (dos soluciones). Considera TOOL.
*/
function ik(x, y){
  // Llevar el objetivo al “muñón” de la segunda barra restando la pinza
  // x' = x - TOOL*cos(theta), y' = y - TOOL*sin(theta)  -> pero theta desconocido.
  // Aproximación: considerar la orientación final alineada con el eslabón 2;resolver sobre radio efectivo.
  // Equivalente: aumentar el alcance del segundo eslabón: L2eff = L2 + TOOL.
  const L2eff = L2 + TOOL;

  const r2 = x*x + y*y;
  const r = Math.sqrt(r2);

  // Ley de cosenos para q2 (codo)
  let c2 = (r2 - L1*L1 - L2eff*L2eff) / (2*L1*L2eff);
  c2 = clamp(c2, -1, 1);
  const s2_pos = Math.sqrt(1 - c2*c2);
  const s2_neg = -s2_pos;

  const q2_up   = Math.atan2(s2_pos, c2);
  const q2_down = Math.atan2(s2_neg, c2);

  function q1_from(q2sel){
    const k1 = L1 + L2eff*Math.cos(q2sel);
    const k2 = L2eff*Math.sin(q2sel);
    return Math.atan2(y, x) - Math.atan2(k2, k1);
  }

  const q1_down = q1_from(q2_down);
  const q1_up = q1_from(q2_up);

  return {
    down: {q1:q1_down, q2:q2_down},
    up:   {q1:q1_up,   q2:q2_up},
    reachable: isReachable(x,y)
  };
}

/* Alcanzabilidad del TCP:
   Radio mínimo y máximo con pinza.
*/
function isReachable(x, y){
  const r = Math.hypot(x, y);
  const rmax = L1 + L2 + TOOL;
  const rmin = Math.max(0, Math.abs(L1 - (L2 + TOOL)));
  return (rmin - 1e-6 <= r && r <= rmax + 1e-6);
}

/* ============================
   Dibujo
============================ */
function drawScene(){
  // sistema de referencia: origen en el centro, +x a la derecha, +y hacia arriba.
  ctx.clearRect(0,0,cvs.width,cvs.height);

  // Fondo cuadriculado
  drawGrid();

  // Dibujar trayectoria punteada acumulada
  drawDashedPath(cartPath, '#93c5fd');

  // Cinemática directa actual
  const J0 = {x:0, y:0};
  const J1 = {x:L1*Math.cos(q1), y:L1*Math.sin(q1)};
  const J2 = {x:J1.x + L2*Math.cos(q1+q2), y:J1.y + L2*Math.sin(q1+q2)};
  const TCP = {x:J2.x + TOOL*Math.cos(q1+q2), y:J2.y + TOOL*Math.sin(q1+q2)};

  // Ejes y workspace
  drawWorkspace();

  // Brazos
  drawLink(J0, J1, '#22d3ee', 6);
  drawLink(J1, J2, '#34d399', 6);
  drawLink(J2, TCP, '#f59e0b', 3); // pinza

  // Juntas
  drawJoint(J0, '#e5e7eb');
  drawJoint(J1, '#e5e7eb');
  drawJoint(J2, '#e5e7eb');

  // TCP
  drawTCP(TCP, '#fca5a5');

  // Texto info
  drawInfo(TCP);
}

function worldToCanvas(p){
  // Escala: 1 cm = 6 px  -> campo ~ (600px/6)=100cm por lado aprox
  const scale = 6;
  const cx = cvs.width/2 + p.x*scale;
  const cy = cvs.height/2 - p.y*scale;
  return {x:cx, y:cy};
}
function drawGrid(){
  const scale=6;
  ctx.save();
  ctx.lineWidth=1;
  for(let i=0;i<=cvs.width;i+=10*scale){
    ctx.strokeStyle = i===cvs.width/2 ? '#475569' : '#1f2937';
    ctx.beginPath(); ctx.moveTo(i,0); ctx.lineTo(i,cvs.height); ctx.stroke();
  }
  for(let j=0;j<=cvs.height;j+=10*scale){
    ctx.strokeStyle = j===cvs.height/2 ? '#475569' : '#1f2937';
    ctx.beginPath(); ctx.moveTo(0,j); ctx.lineTo(cvs.width,j); ctx.stroke();
  }
  ctx.restore();
}
function drawLink(a,b,color,w){
  const A = worldToCanvas(a), B = worldToCanvas(b);
  ctx.save();
  ctx.strokeStyle=color; ctx.lineWidth=w; ctx.lineCap='round';
  ctx.beginPath(); ctx.moveTo(A.x,A.y); ctx.lineTo(B.x,B.y); ctx.stroke();
  ctx.restore();
}
function drawJoint(p,color){
  const P = worldToCanvas(p);
  ctx.save();
  ctx.fillStyle=color; ctx.beginPath();
  ctx.arc(P.x,P.y,5,0,Math.PI*2); ctx.fill();
  ctx.restore();
}
function drawTCP(p,color){
  const P = worldToCanvas(p);
  ctx.save();
  ctx.fillStyle=color; ctx.beginPath();
  ctx.arc(P.x,P.y,5,0,Math.PI*2); ctx.fill();
  ctx.restore();
}
function drawDashedPath(points, color){
  if(points.length<2) return;
  ctx.save();
  ctx.strokeStyle=color; ctx.setLineDash([6,6]); ctx.lineWidth=2;
  ctx.beginPath();
  const p0=worldToCanvas(points[0]); ctx.moveTo(p0.x,p0.y);
  for(let i=1;i<points.length;i++){
    const p=worldToCanvas(points[i]); ctx.lineTo(p.x,p.y);
  }
  ctx.stroke();
  ctx.restore();
}
function drawWorkspace(){
  // Anillos rmin y rmax
  const rmax = L1 + L2 + TOOL;
  const rmin = Math.max(0, Math.abs(L1 - (L2 + TOOL)));
  const C = worldToCanvas({x:0,y:0});
  const scale=6;

  ctx.save();
  ctx.lineWidth=1.5;
  // rmax
  ctx.strokeStyle='#64748b';
  ctx.beginPath(); ctx.arc(C.x, C.y, rmax*scale, 0, Math.PI*2); ctx.stroke();
  // rmin
  ctx.setLineDash([4,4]);
  ctx.beginPath(); ctx.arc(C.x, C.y, rmin*scale, 0, Math.PI*2); ctx.stroke();
  ctx.restore();
}
function drawInfo(TCP){
  ctx.save();
  ctx.fillStyle='#94a3b8';
  ctx.font='12px system-ui';
  ctx.fillText(`q1 = ${(q1).toFixed(3)} rad (${(q1*180/Math.PI).toFixed(1)}°)`, 10, 18);
  ctx.fillText(`q2 = ${(q2).toFixed(3)} rad (${(q2*180/Math.PI).toFixed(1)}°)`, 10, 34);
  ctx.fillText(`TCP = (${TCP.x.toFixed(1)} cm, ${TCP.y.toFixed(1)} cm)`, 10, 50);
  ctx.restore();
}

/* ============================
   Gráficas de qd(t)
============================ */
function plotSignal(ctx2d, t, y, color, ymin, ymax, ylabel){
  // Limpiar
  ctx2d.clearRect(0,0,ctx2d.canvas.width, ctx2d.canvas.height);
  const W = ctx2d.canvas.width, H = ctx2d.canvas.height;
  // Ejes
  ctx2d.save();
  ctx2d.strokeStyle = '#1f2937'; ctx2d.lineWidth=1;
  for(let i=0;i<=10;i++){
    const yline = (H-20)*i/10 + 10;
    ctx2d.beginPath(); ctx2d.moveTo(40, yline); ctx2d.lineTo(W-10, yline); ctx2d.stroke();
  }
  // Marco
  ctx2d.strokeStyle = '#334155';
  ctx2d.strokeRect(40, 10, W-50, H-20);

  // Etiquetas
  ctx2d.fillStyle='#94a3b8'; ctx2d.font='12px system-ui';
  ctx2d.fillText(`${ylabel}`, 5, 14);
  ctx2d.fillText(`t [s]`, W-40, H-6);

  // Curva
  if(t.length>1){
    const t0 = t[0], tf = t[t.length-1];
    ctx2d.strokeStyle=color; ctx2d.lineWidth=2;
    ctx2d.beginPath();
    for(let i=0;i<t.length;i++){
      const tx = 40 + (W-50)*(t[i]-t0)/(tf-t0 || 1);
      const yy = H-10 - (H-20)*( (y[i]-ymin) / ((ymax-ymin) || 1) );
      if(i===0) ctx2d.moveTo(tx, yy); else ctx2d.lineTo(tx, yy);
    }
    ctx2d.stroke();
  }
  ctx2d.restore();
}

/* ============================
   Trayectorias y actualización
============================ */
function computeTrajectory(x0,y0, x1,y1, ti, tf){
  const T = Math.max(1e-6, tf - ti);
  const px = quintic(x0, 0, 0, x1, 0, 0, T);
  const py = quintic(y0, 0, 0, y1, 0, 0, T);

  const tVec=[], xVec=[], yVec=[], q1Vec=[], q2Vec=[];
  for(let t=0; t<=T+1e-9; t+=DT_SAMPLE){
    const {p:xt}=px(t), {p:yt}=py(t);
    // IK para cada punto (usar rama seleccionada en UI)
    const sol = ik(xt, yt);
    if(!sol.reachable){
      // saltar; dejar hueco para la punteada
      continue;
    }
    const branch = (elBranch.value==='up' ? sol.up : sol.down);
    tVec.push(ti + t);
    xVec.push(xt); yVec.push(yt);
    q1Vec.push(branch.q1); q2Vec.push(branch.q2);
  }
  return {t:tVec, x:xVec, y:yVec, q1:q1Vec, q2:q2Vec};
}

function updatePlots(traj){
  if(traj.q1.length<2){
    plotSignal(plotQ1, [0,1], [0,0], '#22d3ee', -1, 1, 'q1d(t)');
    plotSignal(plotQ2, [0,1], [0,0], '#34d399', -1, 1, 'q2d(t)');
    return;
  }
  const q1min = Math.min(...traj.q1), q1max = Math.max(...traj.q1);
  const q2min = Math.min(...traj.q2), q2max = Math.max(...traj.q2);
  plotSignal(plotQ1, traj.t, traj.q1, '#22d3ee', q1min-0.2, q1max+0.2, 'q1d(t)');
  plotSignal(plotQ2, traj.t, traj.q2, '#34d399', q2min-0.2, q2max+0.2, 'q2d(t)');
}

/* ============================
   Interacción
============================ */
btnMove.addEventListener('click', ()=>{
  const xd = parseFloat(elXd.value);
  const yd = parseFloat(elYd.value);
  const ti = parseFloat(elTi.value);
  const tf = parseFloat(elTf.value);

  if(!isFinite(xd) || !isFinite(yd)) return;

  if(!isReachable(xd, yd)){
    window.alert('⚠️ Punto fuera del espacio de trabajo.');
    return;
  }

  // Calcular trayectoria desde posición actual TCP
  const start = fk(q1,q2);
  const traj = computeTrajectory(start.x, start.y, xd, yd, ti, tf);
  lastTrajectory = traj;

  // Dibujar trayectoria punteada (acumular)
  cartPath = cartPath.concat(traj.x.map((_,i)=>({x:traj.x[i], y:traj.y[i]})));

  // Actualizar gráficas
  updatePlots(traj);

  // Mover robot
  const iksol = ik(xd, yd);
  const branch = (elBranch.value==='up' ? iksol.up : iksol.down);
  if(elAnimate.checked && traj.q1.length>1){
    animateToTrajectory(traj);
  }else{
    q1 = branch.q1; q2 = branch.q2;
    tcp = fk(q1,q2);
    drawScene();
  }
});

btnHome.addEventListener('click', ()=>{
  // Posición inicial TCP y q1 = 90°
  const xd = HOME_X, yd = HOME_Y;
  if(!isReachable(xd, yd)){
    window.alert('⚠️ La posición inicial está fuera del espacio de trabajo.');
    return;
  }
  const ti = parseFloat(elTi.value);
  const tf = parseFloat(elTf.value);

  // Trayectoria desde estado actual hasta HOME
  const start = fk(q1,q2);
  const traj = computeTrajectory(start.x, start.y, xd, yd, ti, tf);
  lastTrajectory = traj;
  cartPath = cartPath.concat(traj.x.map((_,i)=>({x:traj.x[i], y:traj.y[i]})));
  updatePlots(traj);

  // Forzar q1 = 90° en home: resolver q2 desde FK aproximado
  const iksol = ik(xd, yd);
  let q1home = Math.PI/2;
  let q2home = (iksol.down.q1 !== undefined)
    ? (iksol.down.q2 + (q1home - iksol.down.q1))
    : 0;

  if(elAnimate.checked && traj.q1.length>1){
    animateToTrajectory(traj, {forceQ1AtEnd:true});
  }else{
    q1 = q1home; q2 = q2home;
    tcp = fk(q1,q2);
    drawScene();
  }
});

btnClear.addEventListener('click', ()=>{
  cartPath = [];
  drawScene();
});

btnRecalc.addEventListener('click', ()=>{
  // Recalcular trayectoria entre último inicio/fin con nuevos ti/tf
  const xd = parseFloat(elXd.value);
  const yd = parseFloat(elYd.value);
  const ti = parseFloat(elTi.value);
  const tf = parseFloat(elTf.value);
  const start = fk(q1,q2);
  const traj = computeTrajectory(start.x, start.y, xd, yd, ti, tf);
  lastTrajectory = traj;
  updatePlots(traj);
  drawScene();
});

/* ============================
   Animación
============================ */
function animateToTrajectory(traj, opts={}){
  if(traj.q1.length<2) return;
  const n = traj.q1.length;
  let i = 0;
  function step(){
    q1 = traj.q1[i];
    q2 = traj.q2[i];
    drawScene();
    if(++i < n){
      requestAnimationFrame(step);
    }else{
      if(opts.forceQ1AtEnd){
        q1 = Math.PI/2;
        // Ajuste leve de q2 para mantener TCP aproximado
        const target = {x:HOME_X, y:HOME_Y};
        const sol = ik(target.x, target.y);
        const br = (elBranch.value==='up' ? sol.up : sol.down);
        q2 = br.q2 + (q1 - br.q1);
        drawScene();
      }
    }
  }
  step();
}

/* ============================
   Inicialización
============================ */
function init(){
  // Ir a Home (q1=90°) y TCP en (14,14) cm
  const sol = ik(HOME_X, HOME_Y);
  const br = sol.down;
  q1 = Math.PI/2;
  q2 = br.q2 + (q1 - br.q1);
  tcp = fk(q1,q2);
  drawScene();

  // Preparar una trayectoria base (vacía) en plots
  updatePlots({t:[0,20], q1:[q1,q1], q2:[q2,q2]});
}

init();