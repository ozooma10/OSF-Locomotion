import {stage} from "./stage.js";

const byId = id => document.getElementById(id);
const canvas = byId("stage"), status = byId("status");
const buttons = [...document.querySelectorAll("[data-mode]")];
const descriptions = [
  "Light attacks follow your movement. No targeting or step.",
  "Your feet follow input. Your torso guides the cut.",
  "The last step and turn line up the strike.",
  "Turn into the cut as you pass. A short step helps only as you close in.",
  "You face the camera during a cut. The cut fits where the enemy will be."
];
const keys = new Set(), taps = new Set();
let requested = 0, active = 0, paused = false, reset = "R", waiting = false;
let scene, info, yaw = 0, pitch = .34, zoom = 6.1, contacts = 0;
let last = 0, debt = 0, padButtons = [], padActive = false;
const ws = new WebSocket("ws://" + location.host + "/play");
ws.binaryType = "arraybuffer";

function message(text) {
  status.textContent = text;
  status.hidden = !text;
}
function mode(index) {
  requested = (index + buttons.length) % buttons.length;
  buttons.forEach((button, i) => {
    button.setAttribute("aria-pressed", i === active);
    button.classList.toggle("pending", requested !== active && i === requested);
  });
  byId("description").textContent = requested === active ? descriptions[active] :
    "Next swing · " + buttons[requested].lastChild.textContent;
}
function clearInput() {
  keys.clear();
  taps.clear();
  // Keep the last gamepad sample. Changing mouse capture must not repeat a held bumper.
}
function pause(value) {
  paused = value;
  clearInput();
  debt = 0;
  last = performance.now();
  byId("pause").querySelector("span").textContent = paused ? "Resume" : "Pause";
  if (paused) document.exitPointerLock();
  message(paused ? "Paused  ·  Press P to resume" : "");
}
function restart(where = "R") {
  pause(false);
  reset = where;
  yaw = 0;
  pitch = .34;
  zoom = 6.1;
  contacts = 0;
  byId("hits").textContent = 0;
}
function toggle(id) {
  const el = byId(id);
  el.setAttribute("aria-pressed", el.getAttribute("aria-pressed") !== "true");
}
function controls(gamepad) {
  padActive = gamepad;
  byId("keyboard").hidden = gamepad;
  byId("pad").hidden = !gamepad;
}
byId("reset").onclick = () => restart();
byId("close").onclick = () => restart("T");
byId("pause").onclick = () => pause(!paused);
for (const id of ["motion","recoil"]) byId(id).onclick = () => toggle(id);
const actions = {KeyM:()=>toggle("motion"), KeyK:()=>toggle("recoil"), KeyR:restart, KeyT:()=>restart("T"),
  KeyP:()=>pause(!paused)};
buttons.forEach((button,i) => {
  const select = () => mode(i);
  actions["Digit"+(i+1)] = select;
  button.onclick = select;
});
addEventListener("keydown", event => {
  if (event.ctrlKey || event.metaKey || event.altKey) return;
  if (event.code === "Space") event.preventDefault();
  if (event.repeat) return;
  if (padActive) controls(false);
  if (actions[event.code]) { actions[event.code](); return; }
  if (paused) return;
  keys.add(event.code);
  if (["KeyJ","KeyL","Space"].includes(event.code)) taps.add(event.code);
});
addEventListener("keyup", e => keys.delete(e.code));
addEventListener("blur", () => { if (scene && !paused) pause(true); });
canvas.oncontextmenu = event => event.preventDefault();
canvas.onmousedown = event => {
  if (paused) { pause(false); return; }
  if (document.pointerLockElement !== canvas) {
    canvas.requestPointerLock()?.catch(() => message("Mouse capture unavailable · Q and E turn the camera"));
    return;
  }
  if (event.button === 0 || event.button === 2) {
    const code = event.button === 0 ? "KeyJ" : "KeyL";
    keys.add(code);
    taps.add(code);
  }
};
addEventListener("mouseup", e => keys.delete(e.button === 0 ? "KeyJ" : "KeyL"));
document.onpointerlockchange = () => {
  clearInput();
  byId("lock").textContent = document.pointerLockElement ? "Esc" : "Click arena";
  byId("lock").nextSibling.textContent = document.pointerLockElement ? " Release mouse" : " Mouse look";
};
function turn(dx,dy) {
  yaw = (yaw+dx) % (2*Math.PI);
  pitch = Math.max(.08,Math.min(1.24,pitch+dy));
}
addEventListener("mousemove", e => {
  if (document.pointerLockElement === canvas && !paused) turn(e.movementX*.0025,e.movementY*.0025);
});
canvas.onwheel = e => { zoom = Math.min(9.2, Math.max(4.8, zoom+e.deltaY*.004)); };

const pressed = key => keys.has(key) || taps.has(key);
function sample(dt) {
  const pad = Array.from(navigator.getGamepads?.() || []).find(p => p?.mapping === "standard");
  const axis = i => {
    const a = pad?.axes[i] || 0;
    return Math.sign(a)*Math.max(0,(Math.abs(a)-.14)/.86);
  };
  const down = pad?.buttons.map(b=>b.pressed) || [];
  const edge = i => down[i] && !padButtons[i];
  if (pad && !padActive && (down.some(Boolean) || axis(0) || axis(1))) controls(true);
  if (!pad && padActive) controls(false);
  if (edge(4)) mode(requested-1);
  if (edge(5)) mode(requested+1);
  if (edge(8)) restart();
  if (edge(12)) restart("T");
  if (edge(9)) pause(!paused);
  if (edge(2)) taps.add("KeyJ");
  if (edge(3)) taps.add("KeyL");
  if (edge(0)) taps.add("Space");
  padButtons = down;
  if (paused) return;
  turn((pressed("KeyE") - pressed("KeyQ") + axis(2))*dt*2.6,axis(3)*dt*1.7);
  let x = pressed("KeyD") - pressed("KeyA") + axis(0);
  let y = pressed("KeyW") - pressed("KeyS") - axis(1);
  const size = Math.max(1, Math.hypot(x,y));
  let flags = 16 | 32 | info.modes[requested];
  if (pressed("ShiftLeft") || pressed("ShiftRight") || down[10]) flags |= 1;
  if (pressed("ControlLeft")) flags |= 2;
  if (pressed("Space") || down[0]) flags |= 8;
  if (pressed("KeyF") || down[6]) flags |= 64;
  if (pressed("KeyJ") || down[2]) flags |= 128;
  if (pressed("KeyL") || down[3]) flags |= 256;
  if (byId("motion").getAttribute("aria-pressed") === "true") flags |= 512;
  if (byId("recoil").getAttribute("aria-pressed") === "true") flags |= 1024;
  return {x:x/size,y:y/size,flags};
}

function animate(now) {
  const dt = last ? Math.min(.08, (now-last)/1000) : 0;
  last = now;
  const input = sample(dt);
  if (input) {
    debt = Math.min(.1, debt+dt);
    if (!waiting && ws.readyState === WebSocket.OPEN) {
      if (reset) {
        ws.send(reset+requested);
        reset=false;
        waiting=true;
        debt=0;
      } else if (debt>=info.step) {
        const count=Math.min(12, Math.floor(debt/info.step));
        const data=new ArrayBuffer(count*24), floats=new Float32Array(data), ints=new Uint32Array(data);
        for (let i=0;i<count;i++) {
          floats.set([info.step,input.x,input.y,yaw,pitch],i*6);
          ints[i*6+5]=input.flags;
        }
        waiting=true;
        debt-=count*info.step;
        taps.clear();
        ws.send(data);
      }
    }
    scene.render(yaw,pitch,zoom);
  }
  requestAnimationFrame(animate);
}

function receive(bytes) {
  waiting=false;
  if (reset) return;
  const tail=16+7*info.joints;
  for (let offset=0;offset<bytes.byteLength;offset+=info.size) {
    const f=new Float32Array(bytes,offset,info.size/4), ints=new Int32Array(bytes,offset,info.size/4);
    scene.tick(f,ints);
    for (let bits=ints[tail+2];bits;bits &= bits-1) contacts++;
    if (offset+info.size !== bytes.byteLength) continue;
    const current=info.modes.findIndex(bit=>ints[15]&bit);
    if (current !== active) { active=current; mode(requested); }
    byId("hits").textContent=contacts;
    byId("speed").firstChild.textContent=f[6].toFixed(1)+" ";
    const strike=ints[tail], hit=info.strikes[strike]?.hit;
    const name=strike<0 ? "Ready" : strike<info.combo ? "Light "+(strike+1) :
      ["Heavy","Running","Sprint"][strike-info.combo];
    byId("swing").textContent=name;
    byId("phase").style.transform="scaleX("+(hit ? Math.min(1,f[tail+1]/hit) : 0)+")";
    byId("phase").style.opacity=hit ? Math.max(0,1-(f[tail+1]-hit)*4) : 0;
  }
}

ws.onmessage = async event => {
  if (typeof event.data !== "string") { receive(event.data); return; }
  info=JSON.parse(event.data);
  if (info.modes.length !== buttons.length) {
    message("Rebuild the arena preview and restart the server to load all styles.");
    return;
  }
  byId("source").textContent=info.source+"  ·  "+info.dummies+" targets";
  try {
    scene=await stage(canvas,info);
    message("");
    mode(0);
    requestAnimationFrame(animate);
  } catch (error) { message(error.message); console.error(error); }
};
ws.onclose = () => {
  paused = true;
  message("Arena disconnected. Restart the server and refresh.");
};
