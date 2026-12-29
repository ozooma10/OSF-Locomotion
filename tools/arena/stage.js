import * as T from "./three.module.js";

const v = (x, y, z) => new T.Vector3(x, y, z);
const up = v(0, 0, 1);
const steel = (color, metalness = .25) => new T.MeshStandardMaterial({color, metalness, roughness: .55});
const bright = color => new T.MeshBasicMaterial({color});
function put(parent, geometry, material, x, y, z) {
  const part = new T.Mesh(geometry, material);
  part.position.set(x, y, z);
  parent.add(part);
  return part;
}
function box(group, mat, x, y, z, w, d, h) {
  return put(group, new T.BoxGeometry(w, d, h), mat, x, y, z);
}
function drum(group, mat, x, y, z, top, bottom, h, sides = 20) {
  const geo = new T.CylinderGeometry(top, bottom, h, sides).rotateX(Math.PI / 2);
  return put(group, geo, mat, x, y, z);
}
function glowTexture() {
  const data = new Uint8Array(64 * 64 * 4);
  for (let i = 0; i < 4096; ++i) {
    const r = Math.hypot(i % 64 - 31.5, (i >> 6) - 31.5) / 32;
    data.set([255, 255, 255, 255 * Math.pow(Math.max(0, 1 - r * r), 4)], i * 4);
  }
  const map = new T.DataTexture(data, 64, 64);
  map.magFilter = T.LinearFilter;
  map.needsUpdate = true;
  return map;
}

// The workbench's game_body.pack_body format. Each bone points to an actor-space
// joint, so no second traversal of the animation hierarchy is needed.
function suit(buffer, renderer) {
  const length = new DataView(buffer).getUint32(0, true);
  const body = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 4, length)));
  const start = length + 4;
  const floats = (at, n) => new Float32Array(buffer, start + at, n);
  const shorts = (at, n) => new Uint16Array(buffer, start + at, n);
  const indices = shorts(body.boneJoints, body.boneCount);
  const bones = Array.from(indices, () => new T.Bone());
  const inverse = bones.map((_, i) => new T.Matrix4().set(...floats(body.boneMatrices + i * 48, 12), 0, 0, 0, 1));
  const skeleton = new T.Skeleton(bones, inverse);
  const group = new T.Group();
  const formats = {72: T.RGBA_S3TC_DXT1_Format, 78: T.RGBA_S3TC_DXT5_Format, 99: T.RGBA_BPTC_Format};
  function texture(level) {
    if (!level) return null;
    const {width, height, format} = level;
    const data = new Uint8Array(buffer, start + level.data, level.size);
    let map;
    if (format === 29) map = new T.DataTexture(data, width, height);
    else if (formats[format] && renderer.extensions.has(format === 99 ? "EXT_texture_compression_bptc" : "WEBGL_compressed_texture_s3tc_srgb")) {
      map = new T.CompressedTexture([{data, width, height}], width, height, formats[format]);
    } else return null;
    map.colorSpace = T.SRGBColorSpace;
    map.minFilter = map.magFilter = T.LinearFilter;
    map.needsUpdate = true;
    return map;
  }
  for (const part of body.parts) {
    const n = part.vertices, geometry = new T.BufferGeometry();
    geometry.setAttribute("position", new T.BufferAttribute(floats(part.positions, 3*n), 3));
    geometry.setAttribute("normal", new T.BufferAttribute(floats(part.normals, 3*n), 3));
    geometry.setAttribute("uv", new T.BufferAttribute(floats(part.uvs, 2*n), 2));
    geometry.setAttribute("skinIndex", new T.BufferAttribute(shorts(part.bones, 4*n), 4));
    geometry.setAttribute("skinWeight", new T.BufferAttribute(floats(part.weights, 4*n), 4));
    geometry.setIndex(new T.BufferAttribute(shorts(part.triangles, part.indices), 1));
    const map = texture(part.color);
    const fallback = {hair: 0x261e1b, eye: 0x53443b, skin: 0xc98c6d, cloth: 0x899daf};
    const mat = new T.MeshStandardMaterial({map, color: map ? 0xffffff : fallback[part.kind], side: T.DoubleSide, roughness: .72});
    const mesh = new T.SkinnedMesh(geometry, mat);
    mesh.bindMode = T.DetachedBindMode;
    mesh.bind(skeleton, new T.Matrix4());
    mesh.frustumCulled = false;
    mesh.castShadow = true;
    group.add(mesh);
  }
  const position = v(0,0,0), q = new T.Quaternion(), unit = v(1,1,1);
  return {group, update(pose) {
    for (let i = 0; i < bones.length; ++i) {
      const at = 16 + 7 * indices[i];
      bones[i].matrixWorld.compose(position.fromArray(pose, at+4), q.fromArray(pose, at), unit);
    }
  }};
}

function deck(scene) {
  const plate = steel(0x27394a), seam = steel(0x101d2c), edge = steel(0x43576a);
  const strip = bright(0xc2eeff), amber = bright(0xff8551);
  const center = new T.Group();
  center.position.y = 3;
  scene.add(center);
  // A modular flight deck with metre markings and radial range indicators.
  const canvas = document.createElement("canvas");
  canvas.width = canvas.height = 2048;
  const c = canvas.getContext("2d");
  c.fillStyle = "#415467";
  c.fillRect(0,0,2048,2048);
  c.translate(1024,1024);
  for (let i = -8; i <= 8; ++i) for (let j = -8; j <= 8; ++j) {
    c.fillStyle = (i+j)%2 ? "#45596b" : "#435668";
    c.fillRect(i*128+1,j*128+1,126,126);
    c.strokeStyle = "#2a3c4d";
    c.strokeRect(i*128,j*128,128,128);
    c.fillStyle = "#293949";
    c.fillRect(i*128+5,j*128+5,4,4);
    c.fillRect(i*128+119,j*128+119,4,4);
  }
  function circle(radius, width, color) {
    c.lineWidth = width;
    c.strokeStyle = color;
    c.beginPath();
    c.arc(0,0,radius,0,Math.PI*2);
    c.stroke();
  }
  for (const r of [256, 512, 768, 940]) {
    circle(r, 2, "#8498a8");
    circle(r-7, 1, "#617d95");
  }
  circle(788, 22, "#2c4051");
  for (let i=0; i<180; i++) {
    c.rotate(Math.PI/90);
    c.fillStyle = i%5 ? "#758796" : "#c1d0d3";
    c.fillRect(-2, 748, 3, i%5 ? 8 : 18);
    if (i%15<5) {
      c.fillStyle = "#c3814a";
      c.fillRect(-12, 784, 25, 8);
    }
    if (i%5===0) c.fillRect(-1, 500, 2, 10);
  }
  const map = new T.CanvasTexture(canvas);
  map.colorSpace = T.SRGBColorSpace;
  map.anisotropy = 8;
  const floor = put(center, new T.PlaneGeometry(32,32), new T.MeshStandardMaterial({map, roughness:.7}),0,0,0);
  floor.receiveShadow = true;
  put(center, new T.PlaneGeometry(400,400), plate, 0,0,-.01);
  // Open bays beyond the playable area. Leave room to run past the ring.
  for (let i=0; i<32; i++) {
    const bay = new T.Group();
    center.add(bay);
    bay.rotation.z = i*Math.PI/16;
    box(bay,seam,0,23,4.2,4.6,1,8.4);
    box(bay,plate,0,22.3,3.7,3.8,.5,6.7);
    box(bay,edge,0,22.05,.47,4.5,.6,.94);
    box(bay,seam,-2,21.6,4,.62,1.5,8);
    box(bay,strip,-2,20.83,3,.085,.04,4.5);
    box(bay,strip,0,21.72,.85,3.2,.03,.045);
    box(bay,seam,0,21.5,6.5,4.5,1.1,.62);
    if (i%4===0) {
      box(bay,steel(0x8b3323),0,21.9,4.25,1.68,.12,4);
      for (let k=-1;k<=1;k++) box(bay,amber,k*.23,21.81,4.3,.08,.04,1.1-Math.abs(k)*.47);
    } else {
      for (let k=0;k<3;k++) box(bay,seam,0,22,2.3+k*.18,2.1,.2,.07);
    }
  }
  for (const radius of [9, 16, 21]) {
    put(center, new T.TorusGeometry(radius,.21,6,96),seam,0,0,7.5);
    put(center, new T.TorusGeometry(radius,.044,6,96),strip,0,0,7.27);
  }
}

function trainingBot(scene) {
  const root = new T.Group(), body = new T.Group();
  scene.add(root);
  root.add(body);
  const dark = steel(0x1d2835), armor = steel(0xb8c7ce), red = steel(0xdf5133), hot = bright(0xff7043);
  const ring = put(root, new T.RingGeometry(.415,.433,56), bright(0xed744c),0,0,.008);
  drum(root,dark,0,0,.04,.29,.35,.08);
  drum(root,red,0,0,.09,.27,.29,.04);
  drum(body,dark,0,0,.45,.085,.112,.7);
  drum(body,armor,0,0,.59,.135,.12,.32,8);
  drum(body,dark,0,0,1.08,.218,.15,.66,8);
  drum(body,red,0,0,.91,.176,.15,.15,8);
  drum(body,armor,0,0,1.24,.245,.18,.31,8);
  box(body,red,0,.21,1.26,.17,.045,.2);
  box(body,hot,0,.236,1.26,.1,.01,.035);
  drum(body,dark,0,0,1.47,.085,.105,.22);
  for (const d of [-1,1]) {
    drum(body,dark,.274*d,0,1.23,.072,.052,.27,8).rotation.y = -.14*d;
    drum(body,red,.257*d,0,1.33,.091,.098,.14,8);
    drum(body,armor,.315*d,.05,1.01,.07,.052,.23,8).rotation.x = .5;
  }
  drum(body,dark,0,0,1.605,.15,.119,.215,8);
  drum(body,armor,0,0,1.71,.104,.159,.096,8);
  box(body,hot,0,.132,1.62,.19,.028,.034);
  root.traverse(obj => { if (obj.isMesh && obj !== ring) obj.castShadow = true; });
  return (x,y,age,blow,player,selected) => {
    root.position.set(x,y,0);
    const angle = Math.atan2(player.x-x,player.y-y);
    root.rotation.z = -angle;
    const kick = Math.sin(Math.min(1,age/.34)*Math.PI) * .28;
    body.rotation.set(-Math.cos(blow-angle)*kick, Math.sin(blow-angle)*kick, 0);
    armor.emissive.setRGB(1,.27,.04).multiplyScalar(Math.max(0, 1-age/.22)*3);
    ring.material.color.set(age < .18 ? 0xffffff : selected ? 0xffdb80 : 0xe96540);
    ring.scale.setScalar(selected ? 1.18 : 1);
  };
}

function blade(scene, length, texture) {
  const handle = new T.Group(), metal = steel(0x697c8e,.75), dark = steel(0x10161a);
  scene.add(handle);
  drum(handle,dark,0,0,-.025,.022,.022,.25);
  for (const z of [-.145,-.11,-.08,-.05,-.02,.01,.08]) drum(handle,metal,0,0,z,.026,.026,.013);
  drum(handle,metal,0,0,.052,.029,.021,.056);
  drum(handle,bright(0xefffff),0,0,(length+.08)/2,.012,.013,length-.08);
  for (const r of [.023,.042,.07]) {
    const mat = new T.MeshBasicMaterial({color:0x20bbff, transparent:true, opacity:.3*.04/r,
      depthWrite:false, blending:T.AdditiveBlending});
    drum(handle,mat,0,0,(length+.08)/2,r,r,length-.06);
  }
  const light = new T.PointLight(0x26bdff,2.2,2.1);
  light.position.z = .43;
  handle.add(light);
  const aura = new T.SpriteMaterial({map:texture,color:0x009dff,transparent:true,opacity:.24,depthWrite:false,blending:T.AdditiveBlending});
  for (let i=0;i<14;i++) {
    const sprite = new T.Sprite(aura);
    sprite.scale.setScalar(.34);
    sprite.position.z = .1 + (length-.1)*i/13;
    handle.add(sprite);
  }

  const trail = new T.BufferGeometry(), samples = [];
  const points = new T.BufferAttribute(new Float32Array(6*12),3);
  trail.setAttribute("position",points);
  const triangles = [], colors = [];
  for (let i=0;i<12;i++) {
    if (i<11) triangles.push(2*i,2*i+1,2*i+2,2*i+2,2*i+1,2*i+3);
    const a = (1-i/11)**2;
    colors.push(0,.09*a,.14*a, .12*a,.65*a,a);
  }
  trail.setIndex(triangles);
  trail.setAttribute("color",new T.Float32BufferAttribute(colors,3));
  const ribbon = put(scene,trail,new T.MeshBasicMaterial({vertexColors:true,side:T.DoubleSide,
    transparent:true,opacity:.44,depthWrite:false,blending:T.AdditiveBlending}),0,0,0);
  ribbon.frustumCulled = false;
  return (actor, frame, at, cutting) => {
    handle.position.fromArray(frame,at+4).applyQuaternion(actor.quaternion).add(actor.position);
    handle.quaternion.fromArray(frame,at).premultiply(actor.quaternion);
    if (!cutting || frame[0] <= (samples[0]?.time ?? 0)) samples.length=0;
    const along = up.clone().applyQuaternion(handle.quaternion);
    samples.unshift({base:handle.position.clone().addScaledVector(along,.1),
      tip:handle.position.clone().addScaledVector(along,length), time:frame[0]});
    samples.length = Math.min(samples.length,12);
    samples.forEach(({base,tip},i) => {
      points.setXYZ(i*2,base.x,base.y,base.z);
      points.setXYZ(i*2+1,tip.x,tip.y,tip.z);
    });
    points.needsUpdate=true;
    trail.setDrawRange(0,6*(samples.length-1));
  };
}

export async function stage(canvas, info) {
  const renderer = new T.WebGLRenderer({canvas,antialias:true,alpha:false});
  renderer.shadowMap.enabled=true;
  renderer.shadowMap.type=T.PCFSoftShadowMap;
  const scene = new T.Scene(), camera = new T.PerspectiveCamera(46,1,.05,150);
  camera.up.copy(up);
  scene.background = new T.Color(0x24394c);
  scene.fog = new T.FogExp2(0x253e54,.036);
  const key = new T.DirectionalLight(0xffead4,2.6);
  key.castShadow = true;
  key.shadow.mapSize.set(1536,1536);
  Object.assign(key.shadow.camera,{left:-9,right:9,top:9,bottom:-9,near:.1,far:38});
  key.shadow.normalBias=.014;
  key.shadow.bias=-.00025;
  const rim = new T.DirectionalLight(0x88d9ff,2.2);
  rim.position.set(-4,6,2);
  scene.add(new T.HemisphereLight(0xe3f4ff,0x869ab7,1.55),key,key.target,rim);
  scene.children[0].position.copy(up);
  deck(scene);
  const response = await fetch("/suit");
  if (!response.ok) throw new Error("Flight suit unavailable");
  const actor = suit(await response.arrayBuffer(),renderer);
  scene.add(actor.group);
  const texture = glowTexture();
  const bots = Array.from({length: info.dummies},()=>trainingBot(scene));
  const saber = blade(scene,info.blade,texture);
  const particles = [], sparks = new T.SpriteMaterial({map:texture,color:0xffc968,blending:T.AdditiveBlending,depthWrite:false});
  const tail = 16 + info.joints*7;
  function tick(frame, ints) {
    const pos = actor.group.position.fromArray(frame,1);
    actor.group.rotation.z = -frame[4];
    actor.update(frame);
    const strike = ints[tail], hit = info.strikes[strike]?.hit;
    saber(actor.group,frame,tail-7,Math.abs(frame[tail+1]-hit)<.21);
    bots.forEach((show,i)=>{
      const at = tail+7+4*i;
      show(frame[at],frame[at+1],frame[at+2],frame[at+3],pos,ints[tail+6]===i);
      if (ints[tail+2] & (1<<i)) {
        for (let j=0;j<23;j++) {
          const spark = new T.Sprite(sparks);
          spark.position.set(frame[at],frame[at+1],1.25);
          scene.add(spark);
          particles.push({spark,since:frame[0],speed:v(Math.random()-.5,Math.random()-.5,Math.random()-.2).multiplyScalar(6)});
        }
      }
    });
    for (let i=particles.length-1;i>=0;i--) {
      const {spark,speed,since} = particles[i], age=frame[0]-since;
      if (age>.36 || age<0) { scene.remove(spark); particles.splice(i,1); continue; }
      speed.z-=12*info.step;
      spark.position.addScaledVector(speed,info.step);
      spark.scale.setScalar(.108*(1-age/.36));
    }
  }
  function render(yaw,pitch,zoom) {
    if (canvas.width!==Math.round(innerWidth*Math.min(devicePixelRatio,1.5)) ||
        canvas.height!==Math.round(innerHeight*Math.min(devicePixelRatio,1.5))) {
      renderer.setPixelRatio(Math.min(devicePixelRatio,1.5));
      renderer.setSize(innerWidth,innerHeight,false);
      camera.aspect=innerWidth/innerHeight;
      camera.updateProjectionMatrix();
    }
    const pos=actor.group.position;
    const forward=v(Math.sin(yaw),Math.cos(yaw),0);
    const target=v(pos.x,pos.y,1.02+pos.z*.65).addScaledVector(forward,.92);
    camera.position.copy(target).addScaledVector(forward,-zoom*Math.cos(pitch));
    camera.position.z+=zoom*Math.sin(pitch);
    camera.lookAt(target);
    key.target.position.copy(pos);
    key.position.copy(pos).add(v(5,-6,12));
    renderer.render(scene,camera);
  }
  return {tick,render};
}
