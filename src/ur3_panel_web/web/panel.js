// Panel UR3e: la página solo habla con el nodo panel_web por HTTP. Él es quien habla con ROS.
//   GET  /api/config            juntas, límites y posturas predefinidas
//   GET  /api/estado            flujo continuo (Server-Sent Events) con el estado del robot, 10 veces/s
//   POST /api/comprobar|mover   {grados: [6], velocidad: 0-1}
//   POST /api/parar
//   POST /api/dashboard/<botón> (solo robot real)

const $ = (sel) => document.querySelector(sel);

const MODOS_ROBOT = {
  NO_CONTROLLER: 'sin controlador', DISCONNECTED: 'desconectado', CONFIRM_SAFETY: 'confirmar seguridad en la tablet',
  BOOTING: 'arrancando', POWER_OFF: 'apagado', POWER_ON: 'encendiéndose', IDLE: 'encendido, con frenos',
  BACKDRIVE: 'backdrive', RUNNING: 'en marcha (frenos liberados)', UPDATING_FIRMWARE: 'actualizando firmware',
};
const MODOS_SEGURIDAD = {
  NORMAL: 'normal', REDUCED: 'reducido', PROTECTIVE_STOP: 'parada de protección: desbloquear',
  RECOVERY: 'recuperación', SAFEGUARD_STOP: 'parada de salvaguarda', SYSTEM_EMERGENCY_STOP: 'parada de emergencia (sistema)',
  ROBOT_EMERGENCY_STOP: 'parada de emergencia (seta)', VIOLATION: 'violación de seguridad', FAULT: 'fallo',
};

let config = null;        // de /api/config
let estado = null;        // último mensaje de /api/estado
let objetivo = null;      // postura objetivo, en grados
let ultimoRegistro = 0;   // id del último mensaje del registro ya mostrado

// ---------------------------------------------------------------- servidor
async function pedir(ruta, cuerpo) {
  try {
    const r = await fetch(ruta, {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(cuerpo || {}),
    });
    return await r.json();
  } catch (e) {
    return { ok: false, mensaje: 'el panel no responde (¿está arrancado el nodo panel_web?)' };
  }
}

function resultado(r) {
  const p = $('#resultado');
  p.textContent = r.mensaje;
  p.className = 'resultado ' + (r.ok ? 'ok' : 'error');
}

// ---------------------------------------------------------------- juntas
function crearJuntas() {
  const cont = $('#juntas');
  config.juntas.forEach((j, i) => {
    const fila = document.createElement('div');
    fila.className = 'junta';
    fila.innerHTML = `
      <div class="nombre"><b>${j.nombre}</b><small>${j.ros.replace('_joint', '')}</small></div>
      <input type="range" min="${j.min}" max="${j.max}" step="1" aria-label="${j.nombre}">
      <input type="number" min="${j.min}" max="${j.max}" step="0.5" class="num" aria-label="${j.nombre} (grados)">
      <span class="actual num">–</span>
      <div class="mas-menos"><button type="button" aria-label="restar">−</button><button type="button" aria-label="sumar">+</button></div>`;
    const [rango, numero] = fila.querySelectorAll('input');
    const [menos, mas] = fila.querySelectorAll('.mas-menos button');
    rango.addEventListener('input', () => fijar(i, Number(rango.value)));
    numero.addEventListener('change', () => fijar(i, Number(numero.value)));
    menos.addEventListener('click', () => fijar(i, objetivo[i] - Number($('#paso').value)));
    mas.addEventListener('click', () => fijar(i, objetivo[i] + Number($('#paso').value)));
    cont.appendChild(fila);
  });
}

function fijar(i, grados) {
  if (!objetivo || Number.isNaN(grados)) return;
  const j = config.juntas[i];
  objetivo[i] = Math.min(j.max, Math.max(j.min, Math.round(grados * 10) / 10));
  pintarObjetivo();
}

function cargar(grados) {
  objetivo = grados.map(Number);
  pintarObjetivo();
  $('#resultado').textContent = '';
}

function pintarObjetivo() {
  document.querySelectorAll('.junta').forEach((fila, i) => {
    const [rango, numero] = fila.querySelectorAll('input');
    rango.value = objetivo[i];
    if (document.activeElement !== numero) numero.value = objetivo[i].toFixed(1);
  });
  pintarDiferencias();
}

function pintarDiferencias() {
  const actual = estado && estado.posiciones;
  document.querySelectorAll('.junta').forEach((fila, i) => {
    fila.querySelector('.actual').textContent = actual ? actual[i].toFixed(1) + '°' : '–';
    fila.classList.toggle('cambia', !!(actual && objetivo && Math.abs(actual[i] - objetivo[i]) > 0.5));
  });
}

// ---------------------------------------------------------------- posturas
function crearPosturas() {
  const cont = $('#posturas');
  config.posturas.forEach((p) => {
    const b = document.createElement('button');
    b.type = 'button';
    b.textContent = p.nombre;
    b.addEventListener('click', () => cargar(p.grados));
    cont.appendChild(b);
  });
}

// Guardadas en el navegador (localStorage). Si el navegador no deja guardar, simplemente no se guardan.
function leerGuardadas() {
  try { return JSON.parse(localStorage.getItem('ur3_panel_posturas')) || []; } catch (e) { return []; }
}
function escribirGuardadas(lista) {
  try { localStorage.setItem('ur3_panel_posturas', JSON.stringify(lista)); } catch (e) { /* sin almacenamiento */ }
  pintarGuardadas();
}
function pintarGuardadas() {
  const cont = $('#guardadas');
  const lista = leerGuardadas();
  cont.innerHTML = lista.length ? '' : '<span class="vacio">Ninguna todavía</span>';
  lista.forEach((p, k) => {
    const grupo = document.createElement('span');
    grupo.className = 'guardada';
    const cargarB = document.createElement('button');
    cargarB.type = 'button';
    cargarB.textContent = p.nombre;
    cargarB.title = p.grados.map((g) => g.toFixed(1)).join(', ') + ' °';
    cargarB.addEventListener('click', () => cargar(p.grados));
    const borrar = document.createElement('button');
    borrar.type = 'button';
    borrar.textContent = '×';
    borrar.setAttribute('aria-label', 'Borrar ' + p.nombre);
    borrar.addEventListener('click', () => escribirGuardadas(leerGuardadas().filter((_, n) => n !== k)));
    grupo.append(cargarB, borrar);
    cont.appendChild(grupo);
  });
}

// ---------------------------------------------------------------- estado del robot
function item(clase, titulo, detalle) {
  return `<li class="${clase}"><span class="punto"></span><span>${titulo}</span>` +
    (detalle ? `<span class="detalle">${detalle}</span>` : '') + '</li>';
}

function pintarConexion(e, conectado) {
  const lista = [];
  lista.push(conectado ? item('ok', 'Panel ↔ ROS') : item('error', 'Panel ↔ ROS', 'sin conexión con el nodo panel_web'));
  if (!e || !conectado) { $('#conexion').innerHTML = lista.join(''); return; }

  lista.push(e.driver ? item('ok', 'Driver de UR (controller_manager)')
    : item('error', 'Driver de UR (controller_manager)', 'no responde: arranca ur3e_sim.launch.py o ur_control.launch.py'));

  const hw = e.hardware.map((h) => `${h.plugin} (${h.estado})`).join(', ');
  const tipos = { simulacion: 'Simulación con MuJoCo', real: 'Robot real', falso: 'Robot falso (sin física)' };
  lista.push(e.tipo ? item('ok', tipos[e.tipo], hw) : item('error', 'Hardware', 'sin datos'));

  const js = e.joint_states;
  if (js.edad === null || js.edad > 1) lista.push(item('error', '/joint_states', 'no llegan'));
  else lista.push(item(js.hz > 100 ? 'ok' : 'aviso', '/joint_states', `${js.hz} Hz`));

  lista.push(e.controlador === 'active' ? item('ok', 'Controlador de trayectorias activo')
    : item('error', 'Controlador de trayectorias', `${e.controlador || 'no existe'}. Activos: ${e.controladores_activos.join(', ') || 'ninguno'}`));

  const simulado = e.tipo !== 'real' ? ' (simulado)' : '';
  if (e.modo_robot) {
    lista.push(item(e.modo_robot === 'RUNNING' ? 'ok' : 'aviso', 'Modo del robot' + simulado,
      MODOS_ROBOT[e.modo_robot] || e.modo_robot));
  }
  if (e.modo_seguridad) {
    lista.push(item(e.modo_seguridad === 'NORMAL' ? 'ok' : 'error', 'Seguridad' + simulado,
      MODOS_SEGURIDAD[e.modo_seguridad] || e.modo_seguridad));
  }
  if (e.programa !== null) {
    lista.push(e.programa ? item('ok', 'Programa External Control en marcha' + simulado)
      : item('aviso', 'Programa External Control parado', 'dale Play (en la tablet o con el botón de Robot real)'));
  }
  if (e.velocidad_tablet !== null) {
    lista.push(item(e.velocidad_tablet > 0 ? 'ok' : 'aviso', 'Velocidad de la tablet' + simulado,
      `${e.velocidad_tablet.toFixed(0)} %`));
  }
  $('#conexion').innerHTML = lista.join('');
}

function pintarInsignia(e, conectado) {
  const ins = $('#insignia');
  let texto = 'SIN DRIVER', clase = 'error';
  if (!conectado) texto = 'PANEL DESCONECTADO';
  else if (e.tipo === 'simulacion') { texto = 'SIMULACIÓN · MuJoCo'; clase = 'simulacion'; }
  else if (e.tipo === 'real') { texto = 'ROBOT REAL'; clase = 'real'; }
  else if (e.tipo === 'falso') { texto = 'ROBOT FALSO'; clase = ''; }
  ins.textContent = texto;
  ins.className = 'insignia ' + clase;
  document.body.classList.toggle('modo-real', conectado && e.tipo === 'real');
}

function pintarTcp(t) {
  const celdas = t
    ? [['X', t.xyz[0], 'mm', 1], ['Y', t.xyz[1], 'mm', 1], ['Z', t.xyz[2], 'mm', 1],
       ['RX', t.rv[0], 'rad', 4], ['RY', t.rv[1], 'rad', 4], ['RZ', t.rv[2], 'rad', 4]]
    : [];
  $('#tcp').innerHTML = celdas.length
    ? celdas.map(([n, v, u, d]) => `<div><dt>${n}</dt><dd class="num">${v.toFixed(d)} ${u}</dd></div>`).join('')
    : '<div><dt>Sin datos</dt><dd>esperando /tf</dd></div>';
}

function pintarRegistro(entradas) {
  const lista = $('#registro');
  entradas.filter((r) => r.id > ultimoRegistro).forEach((r) => {
    const li = document.createElement('li');
    li.innerHTML = `<span class="hora num">${r.hora}</span><span class="${r.nivel}"></span>`;
    li.lastChild.textContent = r.texto;
    lista.prepend(li);
    ultimoRegistro = r.id;
  });
  while (lista.children.length > 60) lista.lastChild.remove();
}

function pintar(e, conectado) {
  estado = conectado ? e : null;
  pintarInsignia(e, conectado);
  pintarConexion(e, conectado);
  if (!conectado) return;

  if (!objetivo && e.posiciones) cargar(e.posiciones.map((g) => Math.round(g * 10) / 10));
  pintarDiferencias();
  pintarTcp(e.tcp);
  pintarRegistro(e.registro);

  const moviendo = !!e.movimiento;
  $('#mover').disabled = moviendo || !e.posiciones;
  $('#comprobar').disabled = !e.posiciones;
  $('#progreso').hidden = !moviendo;
  if (moviendo) $('#progreso div').style.width = (100 * e.movimiento.progreso) + '%';

  document.querySelectorAll('[data-dashboard]').forEach((b) => { b.disabled = !e.dashboard; });
  $('#real-ayuda').textContent = e.dashboard
    ? 'En orden: encender, liberar frenos y Play. La tablet debe estar en modo Remoto.'
    : 'Estos botones solo funcionan con el robot real (en simulación no existe el dashboard de UR).';
}

function conectarEstado() {
  const fuente = new EventSource('/api/estado');  // se reconecta solo si se corta
  fuente.onmessage = (m) => pintar(JSON.parse(m.data), true);
  fuente.onerror = () => pintar(null, false);
}

// ---------------------------------------------------------------- botones
function fraccionVelocidad() { return Number($('#velocidad').value) / 100; }

function pintarVelocidad() {
  const pct = Number($('#velocidad').value);
  $('#velocidad-texto').textContent = `${pct} % · hasta ${(pct / 100 * config.velocidad_max).toFixed(0)} °/s`;
}

async function parar() {
  resultado(await pedir('/api/parar'));
}

async function iniciar() {
  try {
    config = await (await fetch('/api/config')).json();
  } catch (e) {
    $('#insignia').textContent = 'PANEL DESCONECTADO';
    setTimeout(iniciar, 2000);
    return;
  }
  crearJuntas();
  crearPosturas();
  pintarGuardadas();
  pintarVelocidad();
  $('#url-foxglove').textContent = `ws://${location.hostname}:8765`;

  $('#velocidad').addEventListener('input', pintarVelocidad);
  $('#copiar').addEventListener('click', () => estado && estado.posiciones && cargar(estado.posiciones));
  $('#comprobar').addEventListener('click', async () => {
    resultado(await pedir('/api/comprobar', { grados: objetivo, velocidad: fraccionVelocidad() }));
  });
  $('#mover').addEventListener('click', async () => {
    resultado(await pedir('/api/mover', { grados: objetivo, velocidad: fraccionVelocidad() }));
  });
  $('#parar').addEventListener('click', parar);
  document.addEventListener('keydown', (ev) => { if (ev.key === 'Escape') parar(); });

  $('#guardar').addEventListener('submit', (ev) => {
    ev.preventDefault();
    const nombre = $('#nombre-postura').value.trim();
    if (!nombre || !objetivo) return;
    escribirGuardadas([...leerGuardadas(), { nombre, grados: [...objetivo] }]);
    $('#nombre-postura').value = '';
  });

  document.querySelectorAll('[data-dashboard]').forEach((b) => {
    b.addEventListener('click', async () => {
      if (b.dataset.dashboard === 'apagar' && !confirm('¿Apagar el brazo?')) return;
      b.disabled = true;
      resultado(await pedir('/api/dashboard/' + b.dataset.dashboard));
      b.disabled = false;
    });
  });

  conectarEstado();
}

iniciar();
