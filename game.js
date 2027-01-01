import * as THREE from 'three';
import {
  brakeSlipRatio,
  orientedBoxContact,
  rigidBodyContactImpulse,
  initializeWheelAngularVelocity,
  integrateWheelAngularVelocity,
  loadSensitiveFrictionCoefficient,
  sampleTorqueCurve,
  signedBrakeTorque,
} from './vehicle-physics.mjs';
import {RoomEnvironment} from 'three/addons/environments/RoomEnvironment.js';
import {EffectComposer} from 'three/addons/postprocessing/EffectComposer.js';
import {RenderPass} from 'three/addons/postprocessing/RenderPass.js';
import {UnrealBloomPass} from 'three/addons/postprocessing/UnrealBloomPass.js';
import {OutputPass} from 'three/addons/postprocessing/OutputPass.js';

import {RGBELoader} from 'three/addons/loaders/RGBELoader.js';
import {Sky} from 'three/addons/objects/Sky.js';
import {ShaderPass} from 'three/addons/postprocessing/ShaderPass.js';
const V=THREE.Vector3, $=id=>document.getElementById(id), rnd=(a,b)=>a+Math.random()*(b-a);
const clamp=THREE.MathUtils.clamp, wrap=a=>Math.atan2(Math.sin(a),Math.cos(a));
const mobile=matchMedia('(pointer:coarse)').matches, LAPS=3;

const renderer=new THREE.WebGLRenderer({antialias:true,powerPreference:'high-performance'});
let ratio=Math.min(devicePixelRatio,mobile?1.25:1.75);
renderer.shadowMap.enabled=true;renderer.shadowMap.type=THREE.PCFSoftShadowMap;
renderer.toneMapping=THREE.ACESFilmicToneMapping;
document.body.prepend(renderer.domElement);
const scene=new THREE.Scene(), camera=new THREE.PerspectiveCamera(62,1,.6,2000);
scene.environment=new THREE.PMREMGenerator(renderer).fromScene(new RoomEnvironment(renderer),.04).texture;
const R='https://raw.githubusercontent.com/mrdoob/three.js/r160/examples/';
new RGBELoader().load(R+'textures/equirectangular/venice_sunset_1k.hdr',t=>{t.mapping=THREE.EquirectangularReflectionMapping;scene.environment=t});
const dome=new Sky();dome.scale.setScalar(5000);scene.add(dome);const clouds=new THREE.Group();scene.add(clouds);
Object.entries({turbidity:8,rayleigh:2.5,mieCoefficient:.005,mieDirectionalG:.85}).forEach(([k,v])=>dome.material.uniforms[k].value=v);
dome.material.uniforms.sunPosition.value.set(-40,7,60);
scene.fog=new THREE.Fog(0,80,750);
const hemi=new THREE.HemisphereLight(0xbfd4ff,0x33402a,1), sun=new THREE.DirectionalLight(0xffb070,3);
sun.castShadow=true;sun.shadow.mapSize.set(mobile?1024:2048,mobile?1024:2048);
Object.assign(sun.shadow.camera,{left:-40,right:40,top:40,bottom:-40,far:200});sun.shadow.bias=-.0005;
scene.add(hemi,sun,sun.target);
const composer=new EffectComposer(renderer,new THREE.WebGLRenderTarget(1,1,{samples:4,type:THREE.HalfFloatType}));
const bloom=new UnrealBloomPass(new THREE.Vector2(256,256),.25,.35,1.4);
composer.addPass(new RenderPass(scene,camera));composer.addPass(bloom);
const blur=new ShaderPass({uniforms:{tDiffuse:{value:null},amt:{value:0}},vertexShader:'varying vec2 u;void main(){u=uv;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);}',
fragmentShader:'uniform sampler2D tDiffuse;uniform float amt;varying vec2 u;void main(){vec2 d=u-.5;float k=amt*dot(d,d);vec3 c=vec3(0);for(int i=0;i<8;i++)c+=texture2D(tDiffuse,u-d*k*float(i)/8.).rgb;gl_FragColor=vec4(c/8.*(1.-dot(d,d)*.4),1);}'});composer.addPass(blur);composer.addPass(new OutputPass());
function resize(){camera.aspect=innerWidth/innerHeight;camera.updateProjectionMatrix();
  for(const r of [renderer,composer]){r.setPixelRatio(ratio);r.setSize(innerWidth,innerHeight)}}
addEventListener('resize',resize);resize();

// ---------- track ----------
const curve=new THREE.CatmullRomCurve3([[0,0],[0,180],[60,270],[180,260],[240,170],[170,90],[240,0],[220,-110],[100,-150],[10,-110]].map(p=>new V(p[0],0,p[1])),true,'centripetal');
const N=600, P=curve.getSpacedPoints(N).slice(0,N);
const TRACK_LENGTH=curve.getLength(), METERS_PER_SEGMENT=TRACK_LENGTH/N;
const surfaceBump=(i,o=0)=>{const u=((i%N)+N)%N/N*Math.PI*2;return .010*Math.sin(u*43+o*.38)+.004*Math.sin(u*117-o*.9)+.002*Math.sin(u*263+o*1.7)};
const T=P.map((p,i)=>P[(i+1)%N].clone().sub(P[(i+N-1)%N]).normalize()), S=T.map(t=>new V(t.z,0,-t.x));
function tex(w,h,draw,rx=1,ry=1){const c=document.createElement('canvas');c.width=w;c.height=h;draw(c.getContext('2d'));
  const t=new THREE.CanvasTexture(c);t.wrapS=t.wrapT=THREE.RepeatWrapping;t.repeat.set(rx,ry);t.colorSpace=THREE.SRGBColorSpace;t.anisotropy=8;return t}
const noise=(base,n)=>g=>{g.fillStyle=base;g.fillRect(0,0,256,256);for(let i=0;i<n;i++){g.fillStyle=Math.random()<.5?'#0003':'#fff2';g.fillRect(rnd(0,256),rnd(0,256),2,2)}};
const std=o=>new THREE.MeshStandardMaterial(o);
function ribbon(a,b,y,mat,vs){const v=[],uv=[],ix=[];
  for(let i=0;i<=N;i++){const j=i%N;[a,b].forEach((o,u)=>{v.push(P[j].x+S[j].x*o,y+(mat===road?surfaceBump(j,o):0),P[j].z+S[j].z*o);uv.push(u,i*vs)})}
  for(let i=0;i<N;i++){const k=i*2;ix.push(k,k+2,k+1,k+1,k+2,k+3)}
  const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.Float32BufferAttribute(v,3));g.setAttribute('uv',new THREE.Float32BufferAttribute(uv,2));g.setIndex(ix);g.computeVertexNormals();
  const m=new THREE.Mesh(g,mat);m.receiveShadow=true;scene.add(m)}
const road=std({map:tex(256,256,g=>{noise('#3a3b40',9000)(g);g.fillStyle='#eee';g.fillRect(8,0,4,256);g.fillRect(244,0,4,256);g.fillRect(126,0,4,130)}),roughness:.75});
road.normalMap=tex(256,256,g=>{const d=g.createImageData(256,256);for(let i=0;i<d.data.length;i+=4)d.data.set([128+rnd(-55,55),128+rnd(-55,55),255,255],i);g.putImageData(d,0,0)},4,3);road.normalMap.colorSpace=THREE.NoColorSpace;
ribbon(-9,9,.02,road,.15);
const kerb=std({map:tex(8,64,g=>{g.fillStyle='#c22';g.fillRect(0,0,8,64);g.fillStyle='#eee';g.fillRect(0,0,8,32)})});
ribbon(-10.2,-9,.04,kerb,.4);ribbon(9,10.2,.04,kerb,.4);
const ground=new THREE.Mesh(new THREE.PlaneGeometry(2400,2400),std({map:tex(256,256,noise('#3f5a2c',7000),150,150),roughness:1}));
ground.rotation.x=-Math.PI/2;ground.position.y=-.12;ground.receiveShadow=true;scene.add(ground);

// ---------- scenery (instanced) ----------
const dummy=new THREE.Object3D();
function inst(geo,mat,list,shadow){const m=new THREE.InstancedMesh(geo,mat,list.length);
  list.forEach(([x,y,z,r=0,sx=1,sy=1,sz=1],i)=>{dummy.position.set(x,y,z);dummy.rotation.y=r;dummy.scale.set(sx,sy,sz);dummy.updateMatrix();m.setMatrixAt(i,dummy.matrix)});
  m.castShadow=!!shadow;scene.add(m);return m}
const side=(i,o,y)=>[P[i].x+S[i].x*o,y,P[i].z+S[i].z*o,Math.atan2(T[i].x,T[i].z)];
inst(new THREE.BoxGeometry(.4,.8,2.6),std({color:0xc9ced6,metalness:.8,roughness:.35}),P.flatMap((_,i)=>[side(i,-13,.5),side(i,13,.5)]));
function spots(n,min,max){const out=[];while(out.length<n){const x=rnd(-180,430),z=rnd(-330,450);let d=1e9;for(const p of P)d=Math.min(d,(p.x-x)**2+(p.z-z)**2);if(d>min*min&&d<max*max)out.push([x,z])}return out}
const trees=spots(mobile?250:600,18,110).map(([x,z])=>{const s=rnd(.7,1.6);return [x,z,s]});
inst(new THREE.CylinderGeometry(.25,.4,2,6),std({color:0x4a3322}),trees.map(([x,z,s])=>[x,s,z,0,s,s,s]),true);
inst(new THREE.ConeGeometry(2,6,9),std({color:0x1f4a2a,roughness:1}),trees.map(([x,z,s])=>[x,5*s,z,0,s,s,s]),true);
const win=tex(64,128,g=>{g.fillStyle='#000';g.fillRect(0,0,64,128);for(let y=4;y<128;y+=10)for(let x=4;x<64;x+=12)if(Math.random()<.4){g.fillStyle='#ffd88a';g.fillRect(x,y,7,5)}});
const towers=std({color:0x56657d,metalness:.5,roughness:.3,emissive:0xffffff,emissiveMap:win,emissiveIntensity:.8});
inst(new THREE.BoxGeometry(1,1,1),towers,spots(90,45,150).map(([x,z])=>{const h=rnd(18,60);return [x,h/2,z,rnd(0,3),rnd(10,18),h,rnd(10,18)]}));
const lamps=[];for(let i=0;i<N;i+=25)lamps.push(side(i,-14,0));
inst(new THREE.CylinderGeometry(.12,.18,8,6),std({color:0x333333}),lamps.map(([x,,z])=>[x,4,z]));
inst(new THREE.SphereGeometry(.5,10,8),std({emissive:0xffd9a0,emissiveIntensity:5}),lamps.map(([x,,z])=>[x,8.2,z]));
inst(new THREE.ConeGeometry(1,1,7),std({color:0x4b4a63,flatShading:true}),Array.from({length:28},(_,i)=>{const a=i/28*6.28,h=rnd(80,210);return [100+Math.cos(a)*750,h/2,60+Math.sin(a)*750,a,rnd(110,180),h,rnd(110,180)]}));
const gate=std({color:0xffb000});
for(const [o,y,w,h] of [[-12,4,.6,8],[12,4,.6,8],[0,8,25,1.4]]){const m=new THREE.Mesh(new THREE.BoxGeometry(w,h,.6),gate);const s=side(0,o,y);m.position.set(s[0],y,s[2]);m.rotation.y=s[3];scene.add(m)}

const wall=[],roof=[],lights=[];for(let i=250;i<312;i+=2){wall.push(side(i,-13.8,3.5),side(i,13.8,3.5));roof.push(side(i,0,7.2));if(i%6===0)lights.push(side(i,-7,6.8),side(i,7,6.8))}
const concrete=std({color:0x777a80,roughness:.9});
inst(new THREE.BoxGeometry(.6,7,5),concrete,wall,true);inst(new THREE.BoxGeometry(28.2,.6,5),concrete,roof,true);
inst(new THREE.BoxGeometry(.6,.12,2.5),std({emissive:0xfff0d0,emissiveIntensity:4}),lights);

const seats=[];for(let i=4;i<44;i++)for(let k=0;k<5;k++)seats.push(side(i,-17-k*1.3,1.1+k*.8));
inst(new THREE.BoxGeometry(1.3,.8,2.5),concrete,seats.map(([x,y,z,a])=>[x,y-.7,z,a]));
const crowd=inst(new THREE.BoxGeometry(.5,.9,.5),std({}),seats);seats.forEach((_,i)=>crowd.setColorAt(i,new THREE.Color().setHSL(Math.random(),.7,.55)));
[[70,'كورنيش GP'],[200,'هدّي السرعة'],[380,'منحنى خطر'],[520,'GT3D']].forEach(([i,txt])=>{const m=new THREE.Mesh(new THREE.PlaneGeometry(10,3),new THREE.MeshBasicMaterial({map:tex(256,80,g=>{g.fillStyle='#0b3b8c';g.fillRect(0,0,256,80);g.fillStyle='#fff';g.font='900 36px sans-serif';g.textAlign='center';g.fillText(txt,128,52)})}));const [x,,z,a]=side(i,17,0);m.position.set(x,4,z);m.rotation.y=a+Math.PI;scene.add(m)});
// ---------- vehicle families: distinct geometry + independent engineering data ----------
const VEHICLES=[
  {id:'gt',name:'GT Coupe',style:'gt',mass:1480,frontWeight:.54,wheelbase:2.68,track:1.61,cgHeight:.51,yawInertia:2460,inertiaTensor:{roll:760,pitch:1730,yaw:2460},engineInertia:.34,maxTorque:620,idleRPM:900,maxRPM:7600,finalDrive:3.55,gears:[3.05,2.12,1.56,1.22,.98,.80],drivetrain:'RWD',frontDriveShare:0,driveEfficiency:.89,clutchStiffness:2.9,maxCouplingTorque:640,wheelRadius:.345,wheelInertia:1.05,maxBrakeTorque:6900,brakeBias:.62,mu:1.25,tireLoadSensitivity:.90,corneringStiffness:69000,rollingResistance:.014,cdA:.72,downforceArea:1.15,liftArea:.08,frontAeroShare:.43,maxSteer:.49,springRate:31000,damperRate:3650,suspensionRest:.125,suspensionMin:.045,suspensionMax:.225,engineFriction:28,yawDamping:.85,nitroTorque:150,aiTarget:48,torqueCurve:[[900,390],[1500,470],[2500,545],[3500,595],[4500,620],[5500,605],[6500,555],[7600,440]]},
  {id:'hyper',name:'Hypercar AWD',style:'hyper',mass:1390,frontWeight:.43,wheelbase:2.78,track:1.68,cgHeight:.46,yawInertia:2250,inertiaTensor:{roll:720,pitch:1690,yaw:2250},engineInertia:.25,maxTorque:900,idleRPM:950,maxRPM:8800,finalDrive:3.35,gears:[3.0,2.05,1.52,1.20,.98,.80],drivetrain:'AWD',frontDriveShare:.48,driveEfficiency:.92,clutchStiffness:3.25,maxCouplingTorque:900,wheelRadius:.355,wheelInertia:1.12,maxBrakeTorque:8200,brakeBias:.59,mu:1.48,tireLoadSensitivity:.90,corneringStiffness:82000,rollingResistance:.012,cdA:.68,downforceArea:3.25,liftArea:.025,frontAeroShare:.47,maxSteer:.46,springRate:39000,damperRate:4200,suspensionRest:.105,suspensionMin:.035,suspensionMax:.195,engineFriction:34,yawDamping:.95,nitroTorque:210,aiTarget:57,torqueCurve:[[950,540],[1800,680],[3000,790],[4200,870],[5600,900],[6800,880],[7800,815],[8800,650]]},
  {id:'drift',name:'Drift Coupe RWD',style:'drift',mass:1360,frontWeight:.51,wheelbase:2.62,track:1.64,cgHeight:.53,yawInertia:2310,inertiaTensor:{roll:745,pitch:1580,yaw:2310},engineInertia:.30,maxTorque:710,idleRPM:850,maxRPM:7900,finalDrive:3.72,gears:[3.25,2.18,1.58,1.23,1.00,.82],drivetrain:'RWD',frontDriveShare:0,driveEfficiency:.88,clutchStiffness:3.0,maxCouplingTorque:730,wheelRadius:.34,wheelInertia:.96,maxBrakeTorque:6500,brakeBias:.57,mu:1.16,tireLoadSensitivity:.90,corneringStiffness:62000,rollingResistance:.015,cdA:.76,downforceArea:.85,liftArea:.10,frontAeroShare:.40,maxSteer:.68,springRate:28500,damperRate:3300,suspensionRest:.135,suspensionMin:.05,suspensionMax:.24,engineFriction:30,yawDamping:.68,nitroTorque:165,aiTarget:43,torqueCurve:[[850,390],[1500,500],[2500,610],[3500,680],[4700,710],[5800,690],[6900,625],[7900,490]]},
  {id:'gt3',name:'GT3 Track Racer',style:'gt3',mass:1285,frontWeight:.47,wheelbase:2.72,track:1.72,cgHeight:.43,yawInertia:2180,inertiaTensor:{roll:690,pitch:1510,yaw:2180},engineInertia:.28,maxTorque:590,idleRPM:1000,maxRPM:8200,finalDrive:3.68,gears:[3.1,2.16,1.62,1.28,1.04,.86],drivetrain:'RWD',frontDriveShare:0,driveEfficiency:.90,clutchStiffness:3.15,maxCouplingTorque:620,wheelRadius:.35,wheelInertia:1.15,maxBrakeTorque:8800,brakeBias:.64,mu:1.55,tireLoadSensitivity:.90,corneringStiffness:91000,rollingResistance:.013,cdA:.79,downforceArea:4.15,liftArea:.015,frontAeroShare:.49,maxSteer:.45,springRate:43000,damperRate:4700,suspensionRest:.095,suspensionMin:.03,suspensionMax:.18,engineFriction:32,yawDamping:1.0,nitroTorque:120,aiTarget:53,torqueCurve:[[1000,360],[1800,445],[2800,520],[4000,565],[5200,590],[6500,575],[7500,530],[8200,450]]}
];
const torqueAt=(spec,rpm)=>sampleTorqueCurve(spec.torqueCurve,rpm);
function createCarVisual(color,spec){
  const visualGroup=new THREE.Group();
  const body=new THREE.Group();visualGroup.add(body);
  const paint=new THREE.MeshPhysicalMaterial({color,metalness:.58,roughness:.27,clearcoat:1,clearcoatRoughness:.045,envMapIntensity:.85});
  const glass=new THREE.MeshPhysicalMaterial({color:0x101b29,metalness:.12,roughness:.12,clearcoat:1,transparent:true,opacity:.88});
  const rubber=std({color:0x101114,roughness:.92}),chrome=std({color:0xbec6d0,metalness:.92,roughness:.22});
  const dark=std({color:0x171b22,metalness:.45,roughness:.56}),carbon=std({color:0x20252c,metalness:.72,roughness:.42});
  const head=std({color:0xd8ecff,emissive:0xbddcff,emissiveIntensity:2.2}),tail=std({color:0x6b0808,emissive:0xff1616,emissiveIntensity:1.1});
  const caliper=std({color:spec.style==='gt3'?0xffb21a:spec.style==='hyper'?0x2c82ff:0xc92c2c,metalness:.3,roughness:.38});
  const add=(geo,mat,x,y,z,to=body)=>{const m=new THREE.Mesh(geo,mat);m.position.set(x,y,z);m.castShadow=true;m.receiveShadow=true;to.add(m);return m};
  const box=(w,h,d,mat,x,y,z,to=body)=>add(new THREE.BoxGeometry(w,h,d),mat,x,y,z,to);
  const w=spec.style==='hyper'?2.02:spec.style==='gt3'?2.04:spec.style==='drift'?1.91:1.88;
  const l=spec.wheelbase+1.45;
  const shell=add(new THREE.SphereGeometry(1,32,18),paint,0,.57,0);shell.scale.set(w*.52,.245,l*.53);
  const hood=add(new THREE.SphereGeometry(1,24,12),paint,0,.765,l*.245);hood.scale.set(w*.405,.075,l*.225);
  const rearDeck=add(new THREE.SphereGeometry(1,24,12),paint,0,.745,-l*.30);rearDeck.scale.set(w*.42,.065,l*.19);
  box(w*.91,.13,l*.22,carbon,0,.43,l*.34);
  box(w*.91,.16,l*.18,dark,0,.43,-l*.39);
  box(w*1.02,.10,l*.20,carbon,0,.35,l*.36);
  box(w*.98,.12,l*.22,carbon,0,.37,-l*.38);
  // Roofline and glazing proportions vary by vehicle family.
  const cabinLength=spec.style==='hyper'?.39:spec.style==='gt3'?.36:spec.style==='drift'?.43:.40;
  const cabinZ=spec.style==='drift'?.02:-.03;
  const cabin=add(new THREE.SphereGeometry(1,28,16),glass,0,1.025,cabinZ);cabin.scale.set(w*.385,.285,l*cabinLength*.60);
  const roof=add(new THREE.SphereGeometry(1,24,12),paint,0,1.285,cabinZ-.02);roof.scale.set(w*.30,.055,l*cabinLength*.42);
  box(.055,.49,l*cabinLength*.78,paint,-w*.38,1.04,cabinZ);
  box(.055,.49,l*cabinLength*.78,paint,w*.38,1.04,cabinZ);
  // Hood channels, rocker panels and front/rear aero trim.
  for(const side of [-1,1]){
    box(.045,.035,l*.31,carbon,side*w*.31,.795,l*.20);
    box(.10,.20,l*.55,carbon,side*w*.48,.46,0);
    box(.12,.22,.72,paint,side*w*.47,.72,l*.28);
    box(.12,.20,.60,paint,side*w*.47,.70,-l*.28);
    box(.11,.10,.18,chrome,side*w*.53,1.01,.12);
    for(let vent=0;vent<3;vent++)box(.018,.035,.17,dark,side*w*.49,.65,-.03+vent*.07);
    box(.18,.12,.12,chrome,side*w*.49,.89,.15);
  }
  box(w*.28,.09,.13,dark,0,.50,l*.47);
  for(const x of [-.64,.64]){
    box(.42,.085,.12,head,x,.72,l*.455);
    box(.46,.07,.10,tail,x,.78,-l*.455);
    box(.34,.08,.08,head,x,.72,l*.455);
  }
  // Cockpit silhouette, seats and steering wheel.
  box(.72,.34,.54,dark,0,.83,-.10);
  for(const x of [-.27,.27]){box(.22,.34,.24,dark,x,.83,-.22);box(.20,.22,.12,carbon,x,.98,-.20)}
  const steering=new THREE.Mesh(new THREE.TorusGeometry(.16,.018,8,24),chrome);steering.position.set(-.28,1.05,.18);steering.rotation.y=.25;body.add(steering);
  box(.75,.10,.24,dark,0,.84,.25);
  // Family-specific aero: high-efficiency hypercar floor, drift wing, or GT3 rear wing.
  if(spec.style==='hyper'||spec.style==='gt3'||spec.style==='drift'){
    const wingHeight=spec.style==='gt3'?.48:spec.style==='drift'?.36:.23;
    const wingZ=-l*.43;
    for(const x of [-.55,.55])box(.055,wingHeight,.07,carbon,x,.86+wingHeight*.45,wingZ);
    box(w*(spec.style==='gt3'?.94:.84),.075,.31,paint,0,.86+wingHeight,wingZ);
    box(w*.72,.045,.17,carbon,0,.82+wingHeight,wingZ-.05);
  }
  if(spec.style==='hyper'){
    box(.34,.055,l*.40,carbon,0,.40,0);
    for(const x of [-.45,.45])box(.08,.18,.52,carbon,x,.46,-l*.10);
  }
  if(spec.style==='gt3'){
    box(w*.78,.08,.46,carbon,0,.48,-l*.43);
    for(let i=0;i<5;i++)box(.045,.16,.12,carbon,-.35+i*.175,.43,-l*.45);
  }
  // Four independent wheel assemblies with brake discs, calipers and suspension travel.
  const wheelStates=[];
  const wheelZ=spec.wheelbase/2, wheelX=spec.track/2;
  for(const front of [true,false])for(const side of [-1,1]){
    const x=side*wheelX,z=front?wheelZ:-wheelZ;
    const pivot=new THREE.Group();pivot.position.set(x,spec.wheelRadius+.045,z);body.add(pivot);
    const steeringPivot=new THREE.Group();pivot.add(steeringPivot);
    const spinGroup=new THREE.Group();steeringPivot.add(spinGroup);
    const radius=spec.wheelRadius;
    const tire=add(new THREE.CylinderGeometry(radius,radius,.30,28,1),rubber,0,0,0,spinGroup);tire.rotation.z=Math.PI/2;
    const disc=add(new THREE.CylinderGeometry(radius*.68,radius*.68,.055,24),chrome,side*.145,0,0,spinGroup);disc.rotation.z=Math.PI/2;
    const rim=add(new THREE.CylinderGeometry(radius*.53,radius*.53,.065,24),chrome,side*.185,0,0,spinGroup);rim.rotation.z=Math.PI/2;
    for(let n=0;n<8;n++){
      const spoke=box(.035,.045,radius*.72,chrome,side*.225,0,0,spinGroup);spoke.rotation.x=n*Math.PI/4;
    }
    const cal=box(.13,.20,.12,caliper,side*.17,.02,radius*.38,spinGroup);
    const spring=add(new THREE.CylinderGeometry(.075,.075,.30,10,1,true),chrome,0,.13,-.08,pivot);
    const damper=add(new THREE.CylinderGeometry(.035,.035,.28,8),dark,0,.13,-.08,pivot);
    wheelStates.push({x,z,front,side,pivot,steeringPivot,spinGroup,tire,disc,cal,spring,damper,radius,omega:0,compression:spec.suspensionRest,compressionVelocity:0,temp:82,wear:0,absActive:false,brakeTemp:95,initialized:false});
    const arch=add(new THREE.TorusGeometry(radius*1.08,.035,8,32),carbon,side*(wheelX+.16),radius+.045,z,body);arch.rotation.y=Math.PI/2;
  }
  return {visualGroup,body,paint,tail,wheelStates,wheels:wheelStates.map(w=>w.spinGroup),baseColor:color,spec};
}
function makeCar(color,spec){
  const root=new THREE.Group(),v=createCarVisual(color,spec);root.add(v.visualGroup);
  return {...v,root,ai:false,lane:0,skill:1,x:0,z:0,h:0,vx:0,vz:0,vf:0,vl:0,w:0,steer:0,gear:1,rpm:0,engineOmega:spec.idleRPM*Math.PI/30,nos:1,idx:0,prog:0,done:0,finish:0,dmg:0,fuel:42,temp:82,wear:0,pitch:0,pitchVel:0,roll:0,rollVel:0,ax:0,ay:0,downforce:0,dragForce:0,brakeTempFront:95,brakeTempRear:95};
}
function disposeVisual(group){group.traverse(o=>{if(o.geometry)o.geometry.dispose();if(o.material){if(Array.isArray(o.material))o.material.forEach(m=>m.dispose());else o.material.dispose()}})}
function applyVehicleSpec(c,spec){
  if(c.visualGroup){c.root.remove(c.visualGroup);disposeVisual(c.visualGroup)}
  const v=createCarVisual(c.baseColor,spec);c.root.add(v.visualGroup);Object.assign(c,v);c.spec=spec;c.engineOmega=spec.idleRPM*Math.PI/30;c.gear=1;c.dmg=0;c.w=0;c.pitch=0;c.pitchVel=0;c.roll=0;c.rollVel=0;c.ax=0;c.ay=0;c.vx=0;c.vz=0;c.vf=0;c.vl=0;c.brakeTempFront=95;c.brakeTempRear=95;c.wheelStates.forEach(w=>{w.omega=0;w.initialized=false;w.temp=82;w.wear=0;w.brakeTemp=95;w.compression=spec.suspensionRest;w.compressionVelocity=0});
}
const selectedCarIndex=Number($('car').value)||0;
const cars=[0xd8142c,0x1565ff,0xf2f2f2,0x18b56a].map((col,k)=>{
  const spec=VEHICLES[(selectedCarIndex+k)%VEHICLES.length],i=(N-5-k*4)%N,lane=k%2?-4:4;
  const car=makeCar(col,spec);Object.assign(car,{ai:k>0,player:k===0,lane,aiLane:lane,aiTargetLane:lane,aiThink:.15*k,skill:.88+k*.035,x:P[i].x+S[i].x*lane,z:P[i].z+S[i].z*lane,h:Math.atan2(T[i].x,T[i].z),idx:i,prog:i-N});
  scene.add(car.root);return car;
});
const me=cars[0];
const beam=new THREE.SpotLight(0xdde8ff,0,90,.55,.6,1);beam.position.set(0,1,2);beam.target.position.set(0,0,20);me.root.add(beam,beam.target);
// ---------- weather ----------
const rainGeo=new THREE.BufferGeometry(), drops=new Float32Array(1800*6);
for(let i=0;i<drops.length;i+=6){const x=rnd(-30,30),y=rnd(0,25),z=rnd(-30,30);drops.set([x,y,z,x,y-.7,z],i)}
rainGeo.setAttribute('position',new THREE.BufferAttribute(drops,3));
const rain=new THREE.LineSegments(rainGeo,new THREE.LineBasicMaterial({color:0xaac4e8,transparent:true,opacity:.45}));rain.frustumCulled=false;scene.add(rain);
let wet=false;
function weather(w){const [sky,s,h,e,b]={sunset:[0xc9735c,1.7,.6,.75,0],night:[0x0b1430,.5,.5,.55,250],rain:[0x56616f,.9,1.2,.75,80]}[w];
  scene.background=new THREE.Color(sky);scene.fog.color.set(sky);sun.intensity=s;hemi.intensity=h;renderer.toneMappingExposure=e;beam.intensity=b;
  wet=w==='rain';rain.visible=wet;road.roughness=wet?.18:.92;road.metalness=wet?.55:0;clouds.visible=dome.visible=w==='sunset'}
$('weather').onchange=e=>weather(e.target.value);weather('sunset');
$('box').onchange=e=>manual=e.target.value==='1';
$('abs').onchange=e=>absEnabled=e.target.value==='1';
let brakeBiasTouched=false;
$('bias').oninput=e=>{brakeBiasTouched=true;brakeBiasAdjustment=Number(e.target.value)-me.spec.brakeBias;$('biasValue').textContent=`${Math.round(Number(e.target.value)*100)}%`};
$('bias').addEventListener('change',e=>{brakeBiasAdjustment=Number(e.target.value)-me.spec.brakeBias});
$('car').onchange=e=>{const spec=VEHICLES[Number(e.target.value)||0];applyVehicleSpec(me,spec);if(!brakeBiasTouched){$('bias').value=spec.brakeBias;$('biasValue').textContent=`${Math.round(spec.brakeBias*100)}%`}brakeBiasAdjustment=Number($('bias').value)-spec.brakeBias;$('msg').textContent=`تم اختيار ${spec.name}`};
$('finish').onchange=e=>{const [m,ro,cc]=[[.9,.35,1],[.2,.75,0],[1,.05,1]][e.target.value];Object.assign(me.paint,{metalness:m,roughness:ro,clearcoat:cc,envMapIntensity:1})};
function quality(q){const [cap,sh,p]=[[2,4096,1],[1.5,2048,1],[1.25,1024,0],[.8,512,0]][q];ratio=Math.min(devicePixelRatio,cap);post=p;sun.shadow.mapSize.set(sh,sh);sun.shadow.map?.dispose();sun.shadow.map=null;resize()}
$('q').value=mobile?2:1;$('q').onchange=e=>quality(e.target.value);
$('color').oninput=e=>{me.paint.color.set(e.target.value);me.baseColor=e.target.value};

// ---------- input & audio ----------
let assist=1,level=1;const keys={},rec=[],hist=[];let touch=0,rp=-1,tick=0,solo=false,flash=0,lastGear=1;let state='menu',pausedFrom='race',clock=0,count=3.5,view=0,camH=me.h,audio;
function togglePause(){
  if(state==='race'||state==='count'){
    pausedFrom=state;
    state='paused';
    $('pauseOverlay').hidden=false;
    $('pauseBtn').textContent='استكمال';
    for(const k in keys)keys[k]=0;
    touch=0;
  }else if(state==='paused'){
    state=pausedFrom;
    $('pauseOverlay').hidden=true;
    $('pauseBtn').textContent='إيقاف مؤقت';
    last=performance.now();
  }
}
const down=c=>{keys[c]=1;if(c==='KeyP'){togglePause();return}if(manual&&state==='race'){if(c==='KeyE'&&me.gear<6)me.gear++;if(c==='KeyQ'&&me.gear>1)me.gear--}if(c==='KeyC')view=(view+1)%4;if(c==='KeyR'&&rec.length)rp=rp<0?Math.max(0,rec.length-300):-1;if(c==='KeyT')$('tel').hidden=!$('tel').hidden};
addEventListener('keydown',e=>{if(state==='menu')return;if(state==='paused'){if(e.code==='KeyP')togglePause();return}if(e.code==='Escape')location.reload();if(e.code.startsWith('Arrow')||e.code==='Space')e.preventDefault();if(!e.repeat)down(e.code)});
addEventListener('keyup',e=>keys[e.code]=0);addEventListener('blur',()=>{for(const k in keys)keys[k]=0});
for(const b of document.querySelectorAll('[data-k]')){b.onpointerdown=e=>{e.preventDefault();b.setPointerCapture(e.pointerId);down(b.dataset.k)};b.onpointerup=b.onpointercancel=()=>keys[b.dataset.k]=0;b.oncontextmenu=e=>e.preventDefault()}
const pad=$('pad'),slide=e=>{const b=pad.getBoundingClientRect();touch=clamp((e.clientX-b.x-b.width/2)/(b.width*.4),-1,1)};
pad.onpointerdown=e=>{pad.setPointerCapture(e.pointerId);slide(e)};pad.onpointermove=e=>pad.hasPointerCapture(e.pointerId)&&slide(e);pad.onpointerup=pad.onpointercancel=()=>touch=0;
pad.onlostpointercapture=()=>touch=0;
$('rep').onclick=()=>down('KeyR');$('telb').onclick=()=>down('KeyT');$('pauseBtn').onclick=togglePause;$('resumeBtn').onclick=togglePause;$('touchPause').onclick=togglePause;
function sound(){const A=window.AudioContext||window.webkitAudioContext;if(!A)return;const a=new A(), gain=()=>{const g=a.createGain();g.gain.value=0;g.connect(a.destination);return g};
  const eg=gain(), lp=a.createBiquadFilter();lp.frequency.value=900;lp.connect(eg);
  const osc=[['sawtooth',1],['square',.5],['sawtooth',1.51]].map(([type,m])=>{const o=a.createOscillator();o.type=type;o.connect(lp);o.start();return [o,m]});
  const buf=a.createBuffer(1,a.sampleRate,a.sampleRate);buf.getChannelData(0).forEach((_,i,d)=>d[i]=Math.random()*2-1);
  const loop=(freq,q)=>{const n=a.createBufferSource(),f=a.createBiquadFilter(),g=gain();n.buffer=buf;n.loop=true;f.type='bandpass';f.frequency.value=freq;f.Q.value=q;n.connect(f).connect(g);n.start();return g};
  const whistle=a.createOscillator(),wg=gain();whistle.connect(wg);whistle.start();
  audio={a,eg,lp,osc,whistle,wg,skid:loop(1400,6),wind:loop(500,.5),shift:loop(3000,.8),kerb:loop(90,4),thunder:loop(60,.7)}}
$('start').onclick=()=>{if(state!=='menu')return location.reload();sound();quality($('q').value);if(mobile)document.documentElement.requestFullscreen?.().then(()=>screen.orientation.lock?.('landscape')).catch(()=>{});weather($('weather').value);solo=$('mode').value!=='race';assist=+$('assist').value;level=+$('level').value;cars.forEach(c=>c.root.visible=!c.ai||!solo);state='count';$('menu').hidden=true;$('hud').hidden=false;$('touch').hidden=!mobile;document.activeElement.blur()};

// ---------- vehicle dynamics: engine inertia, torque curves, four tire contact patches ----------
const TOP=[0,17,29,41,53,65,110];
let manual=false,absEnabled=true,brakeBiasAdjustment=0,hit=0,post=1;
const magic=(slip,maxForce,stiffness)=>-maxForce*Math.tanh(stiffness*slip/Math.max(maxForce,1));
function drive(c,dt){
  let thr=0,brk=0,st=0,hb=0,boost=0;
  if(c.ai){
    c.aiThink=(c.aiThink||0)-dt;
    c.aiLane=Number.isFinite(c.aiLane)?c.aiLane:c.lane;
    c.aiTargetLane=Number.isFinite(c.aiTargetLane)?c.aiTargetLane:c.lane;
    if(c.aiThink<=0){
      c.aiThink=.28+(c.idx%5)*.025;
      const fx=Math.sin(c.h),fz=Math.cos(c.h),rx=Math.cos(c.h),rz=-Math.sin(c.h);
      let threat=null;
      for(const o of cars){
        if(o===c)continue;
        const dx=o.x-c.x,dz=o.z-c.z,forward=dx*fx+dz*fz,lateral=dx*rx+dz*rz;
        if(forward>2.5&&forward<25&&Math.abs(lateral)<4.7&&(!threat||forward<threat.forward))threat={forward,lateral,car:o};
      }
      // Select a passing lane only when the adjacent corridor is sufficiently clear.
      if(threat){
        const candidates=[-4,0,4].filter(l=>Math.abs(l-c.aiLane)>1.5);
        let bestLane=c.aiLane,bestCost=Infinity;
        for(const lane of candidates){
          let cost=Math.abs(lane-c.aiLane)*.42;
          for(const o of cars){if(o===c)continue;
            const dx=o.x-c.x,dz=o.z-c.z,forward=dx*fx+dz*fz,lateral=dx*rx+dz*rz;
            if(forward>-5&&forward<20&&Math.abs(lateral-lane*.6)<2.8)cost+=18+(20-Math.max(0,forward))*.8;
          }
          if(cost<bestCost){bestCost=cost;bestLane=lane}
        }
        if(bestCost<13)c.aiTargetLane=bestLane;
      }else{
        // Return smoothly to the preferred racing line when the track is clear.
        c.aiTargetLane=c.lane;
      }
      // Defensive response: avoid being boxed in by a fast rival approaching from behind.
      for(const o of cars){
        if(o===c)continue;
        const dx=o.x-c.x,dz=o.z-c.z,forward=dx*fx+dz*fz,lateral=dx*rx+dz*rz;
        if(forward< -3&&forward> -16&&Math.abs(lateral)<3.2&&Math.abs(o.vf)>Math.abs(c.vf)+2){
          c.aiTargetLane=clamp(c.aiLane+(lateral>0?-2.0:2.0),-4,4);break;
        }
      }
    }
    c.aiLane+=(c.aiTargetLane-c.aiLane)*Math.min(1,dt*1.8);
    const look=Math.min(42,10+Math.max(0,c.vf)*.48);
    const j=(c.idx+Math.floor(look/METERS_PER_SEGMENT))%N;
    const laneOffset=c.aiLane*.6;
    const dx=P[j].x+S[j].x*laneOffset-c.x,dz=P[j].z+S[j].z*laneOffset-c.z;
    const aim=wrap(Math.atan2(dx,dz)-c.h);
    st=clamp(-aim*2.55,-1,1);
    const bend=T[c.idx].angleTo(T[(c.idx+Math.floor(32/METERS_PER_SEGMENT))%N]);
    const cornerSpeed=Math.sqrt(8.2*23/Math.max(bend,.018)+18);
    const target=clamp(Math.min(c.spec.aiTarget,cornerSpeed)-Math.abs(aim)*5,18,c.spec.aiTarget)*c.skill*level*(wet?.84:1);
    thr=c.vf<target-.8?1:0;brk=c.vf>target+1.8?clamp((c.vf-target)/9,.18,.75):0;
  }else{
    thr=keys.ArrowUp||keys.KeyW?1:0;brk=keys.ArrowDown||keys.KeyS?1:0;hb=keys.Space?1:0;
    st=(keys.ArrowRight||keys.KeyD?1:0)-(keys.ArrowLeft||keys.KeyA?1:0);
    boost=!!((keys.ShiftLeft||keys.ShiftRight)&&c.nos>0&&thr);c.nos=clamp(c.nos+(boost?-.28:.035)*dt,0,1);
  }
  if(!c.ai){const p=navigator.getGamepads?.()[0];if(p){thr||=+!!p.buttons[7]?.pressed;brk||=+!!p.buttons[6]?.pressed;hb||=+!!p.buttons[0]?.pressed;if(Math.abs(p.axes?.[0]||0)>.12)st=p.axes[0]}}
  if(!c.ai){if(Math.abs(touch)>.001)st=clamp(touch*Number($('sens').value),-1,1);c.esc=assist;if(assist){const [a,slow]=helper(c,st);st=a;if(slow){brk=1;thr=0;boost=0}}}
  c.thr=thr;c.brk=brk;c.handbrake=hb;c.steer+=(st-c.steer)*Math.min(1,dt*7);
  const offset=(c.x-P[c.idx].x)*S[c.idx].x+(c.z-P[c.idx].z)*S[c.idx].z,off=Math.abs(offset)>10.2;
  const accel=tyres(c,thr,brk,hb,boost,off,dt);
  let best=c.idx,bd=1e9;for(let k=-8;k<=8;k++){const i=(c.idx+k+N)%N,d=(P[i].x-c.x)**2+(P[i].z-c.z)**2;if(d<bd){bd=d;best=i}}
  c.prog+=((best-c.idx+N*1.5)%N)-N/2;c.idx=best;
  const side=S[best],o=(c.x-P[best].x)*side.x+(c.z-P[best].z)*side.z;
  if(Math.abs(o)>11.8){const over=o-Math.sign(o)*11.8,vn=c.vx*side.x+c.vz*side.z;c.x-=side.x*over;c.z-=side.z*over;
    if(vn*o>0){if(c===me&&Math.abs(vn)>3){hit=Math.min(1,Math.abs(vn)/18);damage(Math.abs(vn),c.x+side.x*Math.sign(o),c.z+side.z*Math.sign(o))}c.w=(c.w||0)*.5;c.vx=(c.vx-side.x*vn*1.3)*.96;c.vz=(c.vz-side.z*vn*1.3)*.96}}
  if(c.prog>=N*(c.done+1)){c.done++;if(c===me){c.lastLap=clock-(c.lapStart||0);c.lapStart=clock}if(c.done===LAPS&&$('mode').value!=='free')c.finish=clock}
  c.body.rotation.x=c.pitch;c.body.rotation.z=c.roll;
  c.tail.emissiveIntensity=brk||hb?5.5:1.1;
  return accel;
}
function helper(c,st){let slow=false;for(let k=0;k<110&&!slow;k+=4){const i=(c.idx+k)%N,a=T[i].angleTo(T[(i+10)%N]);slow=c.vf>Math.sqrt(7.0*23/Math.max(a,.02)+16*k*2)}
  const j=(c.idx+5+(Math.max(0,c.vf)*.22|0))%N,aim=clamp(-wrap(Math.atan2(P[j].x-c.x,P[j].z-c.z)-c.h)*3,-1,1);
  return [c.vf>3?clamp(st+aim*(st?.35:1),-1,1):st,slow]}
function tyreSurface(i,lateral){
  const idx=((i%N)+N)%N;
  if(Math.abs(lateral)>10.1)return -.12;
  return surfaceBump(idx,lateral);
}
function tyres(c,thr,brk,hb,boost,off,dt){
  const spec=c.spec,mass=spec.mass+(c.fuel||42),speed=Math.abs(c.vf),v=Math.max(speed,1),g=9.81;
  const fx=Math.sin(c.h),fz=Math.cos(c.h),vf=c.vx*fx+c.vz*fz,vl=-c.vx*fz+c.vz*fx;
  const gearIndex=clamp(c.gear-1,0,spec.gears.length-1),gearRatio=spec.gears[gearIndex],wheelRadius=spec.wheelRadius;
  const wheelRpm=Math.abs(vf)/wheelRadius*gearRatio*spec.finalDrive*60/(Math.PI*2);
  const idleOmega=spec.idleRPM*Math.PI/30;
  const engineOmega=Math.max(idleOmega*.82,c.engineOmega||idleOmega);
  const shaftOmega=wheelRpm*Math.PI/30;
  const clutchEngagement=clamp(.24+speed/13,.24,.98);
  const requestedCoupling=(engineOmega-shaftOmega)*spec.clutchStiffness*clutchEngagement;
  const engineRPM=engineOmega*30/Math.PI;
  const combustionTorque=thr*torqueAt(spec,engineRPM);
  const engineDrag=spec.engineFriction+(engineOmega*.035)+(thr?0:22);
  const idleGovernor=engineOmega<idleOmega*1.12?clamp(engineDrag+(idleOmega-engineOmega)*spec.engineInertia*4,0,150):0;
  const availableDriveTorque=Math.max(0,combustionTorque+idleGovernor-engineDrag);
  const couplingTorque=clamp(requestedCoupling,-Math.max(engineDrag,spec.engineFriction*2),Math.min(spec.maxCouplingTorque,availableDriveTorque));
  c.engineOmega=clamp(engineOmega+(combustionTorque+idleGovernor-engineDrag-couplingTorque)/spec.engineInertia*dt,idleOmega*.82,spec.maxRPM*Math.PI/30);
  c.engineTorque=torqueAt(spec,engineRPM);c.idleGovernorTorque=idleGovernor;c.engineLoad=clamp(couplingTorque/Math.max(c.engineTorque,1),-1,1);
  if(c.ai||!manual){if(engineRPM>spec.maxRPM*.91&&c.gear<spec.gears.length)c.gear++;else if(engineRPM<spec.maxRPM*.43&&c.gear>1&&speed>8)c.gear--}
  const activeRatio=spec.gears[clamp(c.gear-1,0,spec.gears.length-1)];
  const wheelDriveTorque=couplingTorque*activeRatio*spec.finalDrive*spec.driveEfficiency+(boost?spec.nitroTorque*activeRatio*spec.finalDrive:0);
  // Brake becomes reverse only near standstill; while rolling backward it must brake, not accelerate farther in reverse.
  const reverseInput=brk&&vf<.9&&vf>=-.25;
  const throttleTorque=reverseInput?-Math.min(260,spec.maxTorque*.42)*activeRatio*spec.finalDrive:wheelDriveTorque;
  const driveTotal=clamp(throttleTorque*(1-(c.dmg||0)*.34),-spec.maxTorque*activeRatio*spec.finalDrive,spec.maxTorque*activeRatio*spec.finalDrive);
  const aeroQ=.5*1.225*speed*speed;
  const downforce=aeroQ*spec.downforceArea,lift=aeroQ*spec.liftArea,netAero=downforce-lift,drag=aeroQ*spec.cdA*(1+(c.dmg||0)*.30);
  c.downforce=downforce;c.lift=lift;c.dragForce=drag;
  const frontStatic=mass*g*spec.frontWeight,rearStatic=mass*g-frontStatic;
  const longTransfer=mass*(c.ax||0)*spec.cgHeight/spec.wheelbase;
  const frontAero=netAero*spec.frontAeroShare,rearAero=netAero-frontAero;
  const frontAxleLoad=Math.max(500,frontStatic-longTransfer+frontAero),rearAxleLoad=Math.max(500,rearStatic+longTransfer+rearAero);
  const lateralTransfer=mass*(c.ay||0)*spec.cgHeight/spec.track;
  const brakeBias=clamp(spec.brakeBias+(c.player?brakeBiasAdjustment:0),.50,.75);
  const brakeCommand=reverseInput?0:clamp(brk+(hb*.0),0,1),brakeFadeF=clamp(1-Math.max(0,c.brakeTempFront-430)/850,.42,1),brakeFadeR=clamp(1-Math.max(0,c.brakeTempRear-430)/850,.42,1);
  const brakeTorqueFront=spec.maxBrakeTorque*brakeBias*brakeCommand*brakeFadeF/2;
  const brakeTorqueRear=spec.maxBrakeTorque*(1-brakeBias)*brakeCommand*brakeFadeR/2+(hb?spec.maxBrakeTorque*.20/2:0);
  const baseFront=frontStatic/2,baseRear=rearStatic/2,lf=spec.wheelbase*(1-spec.frontWeight),lr=spec.wheelbase*spec.frontWeight;
  const steerBase=c.steer*spec.maxSteer/(1+speed/58);
  let sumX=0,sumZ=0,frontFy=0,rearFy=0,brakeHeatFront=0,brakeHeatRear=0,avgCompression=0,avgTemp=0,avgWear=0;
  const yawRate=c.w||0;
  for(const wheel of c.wheelStates){
    const axleLoad=wheel.front?frontAxleLoad:rearAxleLoad,staticLoad=wheel.front?baseFront:baseRear;
    const sideLoad=wheel.side*lateralTransfer*.5;
    const normalLoad=Math.max(180,axleLoad*.5-sideLoad);
    const wheelIndex=c.idx+Math.round(wheel.z/METERS_PER_SEGMENT);
    const laneOffset=(c.x-P[c.idx].x)*S[c.idx].x+(c.z-P[c.idx].z)*S[c.idx].z;
    const surfaceY=tyreSurface(wheelIndex,laneOffset+wheel.x);
    const suspensionTarget=clamp(spec.suspensionRest+(normalLoad-staticLoad)/spec.springRate+surfaceY*.75,spec.suspensionMin,spec.suspensionMax);
    const sprungMass=mass/4,natural=Math.sqrt(spec.springRate/sprungMass),dampingRatio=clamp(spec.damperRate/(2*Math.sqrt(spec.springRate*sprungMass)),.35,1.25);
    const compressionAcc=(suspensionTarget-wheel.compression)*natural*natural-2*dampingRatio*natural*wheel.compressionVelocity;
    wheel.compressionVelocity+=compressionAcc*dt;wheel.compression=clamp(wheel.compression+wheel.compressionVelocity*dt,spec.suspensionMin,spec.suspensionMax);
    wheel.pivot.position.y=wheel.radius+.045+(wheel.compression-spec.suspensionRest)+surfaceY;
    avgCompression+=wheel.compression;avgTemp+=wheel.temp;avgWear+=wheel.wear;
    const wheelLong=vf+yawRate*wheel.x,wheelLat=vl-yawRate*wheel.z;
    const steerAngle=wheel.front?steerBase:0,cs=Math.cos(steerAngle),sn=Math.sin(steerAngle);
    const tireLong=wheelLong*cs+wheelLat*sn,tireLat=wheelLat*cs-wheelLong*sn;
    const slipAngle=Math.atan2(tireLat,Math.max(Math.abs(tireLong),2.2));
    const tempGrip=clamp(1-Math.pow((wheel.temp-88)/185,2),.70,1.06),wearGrip=1-wheel.wear*.23;
    const wetGrip=wet?.69:1,offGrip=off?.63:1;
    const baseMu=spec.mu*tempGrip*wearGrip*wetGrip*offGrip;
    const referenceLoad=mass*g*.25;
    const mu=loadSensitiveFrictionCoefficient(baseMu,normalLoad,referenceLoad,spec.tireLoadSensitivity);
    const maxGrip=Math.max(100,mu*normalLoad),lateralForce=magic(slipAngle,maxGrip,spec.corneringStiffness);
    wheel.frictionCoefficient=mu;
    const axleDriveShare=wheel.front?spec.frontDriveShare:1-spec.frontDriveShare;
    const driveWheelTorque=driveTotal*axleDriveShare/2;
    const wheelBrakeTorque=wheel.front?brakeTorqueFront:brakeTorqueRear;
    // Initialize wheel speed only once. Re-synchronizing a near-zero wheel
    // every frame would make a locked wheel impossible during heavy braking.
    wheel.omega=initializeWheelAngularVelocity(wheel.omega,wheel.initialized,tireLong/wheelRadius);wheel.initialized=true;
    const slipRatio=(wheel.omega*wheelRadius-tireLong)/Math.max(Math.abs(tireLong),3);
    const brakeSlip=brakeSlipRatio(wheel.omega*wheelRadius,tireLong);
    const absActive=(!c.player||absEnabled)&&brakeCommand>0&&brakeSlip>.16;
    wheel.absActive=absActive;wheel.normalLoad=normalLoad;wheel.slipAngle=slipAngle;wheel.slipRatio=slipRatio;wheel.brakeSlipRatio=brakeSlip;wheel.gripLimit=maxGrip;
    const absFactor=absActive?clamp(1-(brakeSlip-.16)*2.7,.18,1):1;
    const brakeTorque=wheelBrakeTorque*absFactor;
    const signedBrake=signedBrakeTorque(brakeTorque,wheel.omega,tireLong/wheelRadius);
    let longForce=(driveWheelTorque-signedBrake)/wheelRadius;
    if(!reverseInput&&brakeCommand===0&&Math.abs(vf)<.35)longForce*=.3;
    const combined=Math.hypot(longForce,lateralForce),frictionScale=combined>maxGrip?maxGrip/combined:1;
    const fxWheel=longForce*frictionScale,fyWheel=lateralForce*frictionScale;
    wheel.longitudinalForce=fxWheel;wheel.lateralForce=fyWheel;wheel.frictionUtilization=clamp(combined/Math.max(maxGrip,1),0,1.5);
    const forceX=fxWheel*sn+fyWheel*cs,forceZ=fxWheel*cs-fyWheel*sn;
    sumX+=forceX;sumZ+=forceZ;
    if(wheel.front)frontFy+=fyWheel;else rearFy+=fyWheel;
    const tireReaction=fxWheel*wheelRadius;
    wheel.omega=integrateWheelAngularVelocity({
      omega:wheel.omega,driveTorque:driveWheelTorque,signedBrake,
      tireReactionTorque:tireReaction,wheelInertia:spec.wheelInertia,dt,
      rollingOmega:tireLong/wheelRadius,
    });
    if(!brakeCommand&&Math.abs(tireLong)>2)wheel.omega+=(tireLong/wheelRadius-wheel.omega)*Math.min(1,dt*2.2);
    const brakePower=brakeTorque*Math.abs(wheel.omega);
    const brakeTemp=wheel.brakeTemp+(brakePower*dt/19000)-(wheel.brakeTemp-28)*(wet?.075:.035)*dt;
    wheel.brakeTemp=clamp(brakeTemp,28,1050);
    if(wheel.front)brakeHeatFront+=wheel.brakeTemp;else brakeHeatRear+=wheel.brakeTemp;
    const tireHeat=(Math.abs(slipAngle)*speed*normalLoad*.000018+Math.abs(slipRatio)*speed*.0006+(brakeCommand?.25:0));
    wheel.temp=clamp(wheel.temp+(tireHeat-(wheel.temp-(wet?24:32))*(wet?.09:.035))*dt,22,165);
    wheel.wear=clamp(wheel.wear+(speed*(Math.abs(slipAngle)*.000012+Math.abs(slipRatio)*.000006)+brakeCommand*.00002)*dt,0,1);
    wheel.steeringPivot.rotation.y=wheel.front?steerBase:0;
    const suspensionTravel=wheel.compression-spec.suspensionRest;
    wheel.spring.scale.y=clamp(1-suspensionTravel/.34,.55,1.35);
    wheel.damper.scale.y=clamp(1-suspensionTravel/.32,.55,1.35);
    wheel.spring.position.y=.13-suspensionTravel*.22;wheel.damper.position.y=.13-suspensionTravel*.22;
    wheel.spinGroup.rotation.x+=wheel.omega*dt;
  }
  c.brakeTempFront=brakeHeatFront/2;c.brakeTempRear=brakeHeatRear/2;
  c.temp=avgTemp/4;c.wear=avgWear/4;
  const avgComp=avgCompression/4;c.body.position.y=-(avgComp-spec.suspensionRest);
  const dragForce=drag*Math.sign(vf||1)+(spec.rollingResistance*mass*g)*Math.sign(vf||1)+(off?mass*2.2*Math.sign(vf||1):0);
  const accelerationLong=(sumZ-dragForce)/mass;
  const accelerationLat=sumX/mass;
  const yawMoment=lf*frontFy-lr*rearFy;
  const yawAcceleration=-yawMoment/spec.inertiaTensor.yaw;
  c.w=(c.w||0)+yawAcceleration*dt;c.w*=Math.exp(-spec.yawDamping*dt);
  const nextVf=vf+(accelerationLong+c.w*vl)*dt,nextVl=vl+(accelerationLat-c.w*vf)*dt;
  c.vx=fx*nextVf-fz*nextVl;c.vz=fz*nextVf+fx*nextVl;c.x+=c.vx*dt;c.z+=c.vz*dt;c.h-=c.w*dt;
  const pitchSpring=spec.springRate*spec.wheelbase*spec.wheelbase*.5,pitchDamping=spec.damperRate*spec.wheelbase*spec.wheelbase*.5;
  const rollSpring=spec.springRate*spec.track*spec.track*.5,rollDamping=spec.damperRate*spec.track*spec.track*.5;
  const pitchMoment=-mass*accelerationLong*spec.cgHeight,rollMoment=mass*accelerationLat*spec.cgHeight;
  c.pitchVel+=(pitchMoment-pitchSpring*c.pitch-pitchDamping*c.pitchVel)/spec.inertiaTensor.pitch*dt;c.pitch+=c.pitchVel*dt;
  c.rollVel+=(rollMoment-rollSpring*c.roll-rollDamping*c.rollVel)/spec.inertiaTensor.roll*dt;c.roll+=c.rollVel*dt;
  c.pitch=clamp(c.pitch,-.16,.16);c.roll=clamp(c.roll,-.18,.18);
  c.ax=accelerationLong;c.ay=accelerationLat;c.vf=nextVf;c.vl=nextVl;c.rpm=clamp(c.engineOmega*30/Math.PI/spec.maxRPM,0,1);
  c.fuel=Math.max(0,(c.fuel??42)-(thr?.075:.006)*dt);if(c.fuel<=0)c.engineOmega=Math.max(spec.idleRPM*Math.PI/30,c.engineOmega*.999);
  return accelerationLong;
}
function runPhysicsDiagnostics(){
  const checks=[];
  checks.push({test:'4 unique vehicle specifications',pass:new Set(VEHICLES.map(v=>v.id)).size===4});
  checks.push({test:'Distinct mass / drivetrain / aero',pass:new Set(VEHICLES.map(v=>`${v.mass}-${v.drivetrain}-${v.downforceArea}`)).size===4});
  checks.push({test:'Torque curves ordered and finite',pass:VEHICLES.every(v=>v.torqueCurve.every((p,i)=>Number.isFinite(p[0])&&Number.isFinite(p[1])&&(!i||p[0]>v.torqueCurve[i-1][0])))});
  checks.push({test:'Brake bias in safe range',pass:VEHICLES.every(v=>v.brakeBias>=.5&&v.brakeBias<=.75)});
  checks.push({test:'Suspension bounds valid',pass:VEHICLES.every(v=>v.suspensionMin<v.suspensionRest&&v.suspensionRest<v.suspensionMax&&v.damperRate>0)});
  checks.push({test:'Chassis inertia tensor positive',pass:VEHICLES.every(v=>v.inertiaTensor&&v.inertiaTensor.roll>0&&v.inertiaTensor.pitch>0&&v.inertiaTensor.yaw>0)});
  checks.push({test:'Front / rear weight distribution valid',pass:VEHICLES.every(v=>v.frontWeight>.3&&v.frontWeight<.7)});
  checks.push({test:'Four wheel states per vehicle',pass:cars.every(c=>c.wheelStates.length===4)});
  checks.push({test:'Unique torque curve peaks',pass:new Set(VEHICLES.map(v=>Math.max(...v.torqueCurve.map(p=>p[1])))).size===4});
  checks.push({test:'Aerodynamic coefficients non-negative',pass:VEHICLES.every(v=>v.cdA>0&&v.downforceArea>=0&&v.liftArea>=0)});
  checks.push({test:'Positive engine inertia and torque',pass:VEHICLES.every(v=>v.engineInertia>0&&v.maxTorque>0&&v.maxRPM>v.idleRPM)});
  checks.push({test:'Tire load sensitivity configured',pass:VEHICLES.every(v=>v.tireLoadSensitivity>0&&v.tireLoadSensitivity<=1)});
  checks.push({test:'Brake torque and wheel inertia positive',pass:VEHICLES.every(v=>v.maxBrakeTorque>0&&v.wheelInertia>0&&v.wheelRadius>0)});
  checks.push({test:'Per-wheel state exposes independent tire telemetry',pass:cars.every(c=>c.wheelStates.every(w=>w.pivot&&w.steeringPivot&&w.spinGroup&&w.radius>0))});
  return checks;
}
function damage(v,px,pz){
  navigator.vibrate?.(90);
  navigator.getGamepads?.()[0]?.vibrationActuator?.playEffect('dual-rumble',{duration:160,strongMagnitude:1});
  me.dmg=clamp((me.dmg||0)+v/105,0,1);me.lastImpact={x:px,z:pz,strength:v};
  me.paint.roughness=clamp(.27+me.dmg*.42,.27,.72);
  me.paint.clearcoat=clamp(1-me.dmg*.6,.35,1);
}
function collide(){
  me.draft=cars.some(o=>{const dx=o.x-me.x,dz=o.z-me.z,f=dx*Math.sin(me.h)+dz*Math.cos(me.h);return f>4&&f<22&&Math.abs(dx*Math.cos(me.h)-dz*Math.sin(me.h))<2.5});
  for(let i=0;i<cars.length;i++)for(let j=i+1;j<cars.length;j++){
    const a=cars[i],b=cars[j],dx=b.x-a.x,dz=b.z-a.z;
    // Broad phase first, then exact oriented-rectangle SAT in the horizontal plane.
    const halfLengthA=a.spec.wheelbase*.5+.72,halfWidthA=a.spec.track*.5+.24;
    const halfLengthB=b.spec.wheelbase*.5+.72,halfWidthB=b.spec.track*.5+.24;
    const broad=Math.hypot(halfLengthA,halfWidthA)+Math.hypot(halfLengthB,halfWidthB);
    if(dx*dx+dz*dz>broad*broad)continue;
    const contact=orientedBoxContact(
      {x:a.x,z:a.z,heading:a.h,halfLength:halfLengthA,halfWidth:halfWidthA},
      {x:b.x,z:b.z,heading:b.h,halfLength:halfLengthB,halfWidth:halfWidthB}
    );
    if(!contact)continue;
    const {x:nx,z:nz}=contact.normal,overlap=contact.depth;
    const massA=a.spec.mass+(a.fuel||42),massB=b.spec.mass+(b.fuel||42);
    const invA=1/massA,invB=1/massB,invTotal=invA+invB;
    // Contact point approximated from opposing support points of the two footprints.
    const support=(c,hl,hw,dir)=>{
      const fx=Math.sin(c.h),fz=Math.cos(c.h),rx=Math.cos(c.h),rz=-Math.sin(c.h);
      return {x:c.x+fx*hl*Math.sign(fx*dir.x+fz*dir.z)+rx*hw*Math.sign(rx*dir.x+rz*dir.z),
              z:c.z+fz*hl*Math.sign(fx*dir.x+fz*dir.z)+rz*hw*Math.sign(rx*dir.x+rz*dir.z)};
    };
    const pa=support(a,halfLengthA,halfWidthA,{x:nx,z:nz});
    const pb=support(b,halfLengthB,halfWidthB,{x:-nx,z:-nz});
    const px=(pa.x+pb.x)*.5,pz=(pa.z+pb.z)*.5;
    const rax=px-a.x,raz=pz-a.z,rbx=px-b.x,rbz=pz-b.z;
    const wa=a.w||0,wb=b.w||0;
    const vax=a.vx+wa*raz,vaz=a.vz-wa*rax;
    const vbx=b.vx+wb*rbz,vbz=b.vz-wb*rbx;
    const relativeNormalVelocity=(vbx-vax)*nx+(vbz-vaz)*nz;
    const invYawA=1/Math.max(500,a.spec.yawInertia||1800),invYawB=1/Math.max(500,b.spec.yawInertia||1800);
    const impulse=rigidBodyContactImpulse({
      relativeNormalVelocity,massA,massB,invYawA,invYawB,raX:rax,raZ:raz,rbX:rbx,rbZ:rbz,
      normalX:nx,normalZ:nz,restitution:.08
    });
    // Small stable positional correction, weighted by inverse mass.
    const correction=Math.max(0,overlap-.015)*.78/invTotal;
    a.x-=nx*correction*invA;a.z-=nz*correction*invA;
    b.x+=nx*correction*invB;b.z+=nz*correction*invB;
    if(impulse>0){
      a.vx-=nx*impulse*invA;a.vz-=nz*impulse*invA;
      b.vx+=nx*impulse*invB;b.vz+=nz*impulse*invB;
      a.w=(a.w||0)+(rax*nz-raz*nx)*impulse*invYawA;
      b.w=(b.w||0)+(rbz*nx-rbx*nz)*impulse*invYawB;
      const closingSpeed=-relativeNormalVelocity;
      if((a===me||b===me)&&closingSpeed>2.5){
        hit=Math.min(1,closingSpeed/10);
        damage(closingSpeed*1.2,px,pz);
      }
    }
  }
}

// ---------- effects ----------
const puffTex=tex(64,64,g=>{const r=g.createRadialGradient(32,32,0,32,32,32);r.addColorStop(0,'#fffa');r.addColorStop(1,'#fff0');g.fillStyle=r;g.fillRect(0,0,64,64)});
const smoke=Array.from({length:60},()=>{const m=new THREE.Sprite(new THREE.SpriteMaterial({map:puffTex,transparent:true,depthWrite:false,opacity:0}));scene.add(m);return m});
for(let i=0;i<40;i++){const c=new THREE.Sprite(new THREE.SpriteMaterial({map:smoke[0].material.map,transparent:true,opacity:.35,depthWrite:false,fog:false}));c.position.set(rnd(-800,1000),rnd(160,260),rnd(-800,900));c.scale.set(rnd(150,300),rnd(50,90),1);clouds.add(c)}
let si=0;function puff(col=0xffffff){const f=Math.sin(me.h),g=Math.cos(me.h),k=si++%2?1:-1,m=smoke[si%60];m.position.set(me.x-f*1.6-g*k,.4,me.z-g*1.6+f*k);m.scale.setScalar(1);m.material.opacity=.5;m.material.color.set(col)}

// ---------- HUD ----------
const ctx=$('map').getContext('2d'), fmt=t=>`${t/60|0}:${(t%60).toFixed(2).padStart(5,'0')}`;
let best;try{best=+localStorage.getItem('raceBest')||0}catch{best=0}
function hud(){
  const rank=1+cars.filter(c=>c!==me&&(c.finish?!me.finish||c.finish<me.finish:!me.finish&&c.prog>me.prog)).length;
  $('pos').textContent=solo?'':`${rank} / 4`;$('lap').textContent=`Lap ${clamp(me.done+1,1,LAPS)} / ${LAPS}`;$('time').textContent=fmt(clock)+(me.lastLap?' | Last '+fmt(me.lastLap):'');
  $('car2').textContent=`Tyre ${Math.round(me.temp??45)}°C ${Math.round(100-(me.wear||0)*100)}% · Fuel ${(me.fuel??40).toFixed(1)}kg`;$('car2').textContent+=` · Damage ${(me.dmg||0)*100|0}% · ${me.spec.name}`;$('brakes').textContent=`ABS ${absEnabled?'ON':'OFF'} · Brake ${Math.round((me.brakeTempFront+me.brakeTempRear)/2||95)}°C · Downforce ${Math.round(me.downforce||0)} N · Drag ${Math.round(me.dragForce||0)} N`;$('best').textContent=best?'Best '+fmt(best):'';
  $('speed').textContent=Math.round(Math.abs(me.vf)*3.6);$('gear').textContent=me.vf<-.5?'R':me.gear;
  $('rpm').style.width=me.rpm*100+'%';$('nos').style.width=me.nos*100+'%';
  hist.push([Math.abs(me.vf)/100,me.thr||0,me.brk||0]);if(hist.length>200)hist.shift();
  if(!$('tel').hidden){const g=$('tel').getContext('2d');g.clearRect(0,0,200,60);['#fff','#3f6','#f44'].forEach((col,k)=>{g.strokeStyle=col;g.beginPath();hist.forEach((v,i)=>g.lineTo(i,58-v[k]*55));g.stroke()})}
  ctx.clearRect(0,0,160,160);const m=(x,z)=>[135-(x+10)*.42,105-z*.3];
  ctx.strokeStyle='#fff8';ctx.lineWidth=4;ctx.beginPath();P.forEach(p=>ctx.lineTo(...m(p.x,p.z)));ctx.closePath();ctx.stroke();
  cars.forEach(c=>{ctx.fillStyle='#'+c.paint.color.getHexString();ctx.beginPath();ctx.arc(...m(c.x,c.z),c===me?6:4,0,7);ctx.fill()});
  if(me.finish&&state==='race'){state='end';if(!best||clock<best)try{localStorage.setItem('raceBest',clock)}catch{}
    let pts=0;try{pts=+localStorage.getItem('pts')||0;if(!solo)pts+=[10,6,4,2][rank-1];localStorage.setItem('pts',pts)}catch{}$('msg').textContent=`نقاط البطولة ${pts} · خلصت في المركز ${rank} بزمن ${fmt(clock)}`;$('start').textContent='سباق جديد';$('menu').hidden=false;$('touch').hidden=true}}

// ---------- loop ----------
let last=performance.now(),acc=0,frames=0,span=0;
renderer.setAnimationLoop(now=>{
  const dt=Math.min((now-last)/1000,.05);last=now;
  if(state==='count'){count-=dt;$('count').textContent=count>.5?Math.min(3,Math.ceil(count-.5)):'انطلق!';if(count<=0){state='race';$('count').textContent=''}}
  if(rp<0&&(state==='race'||state==='end'||(state==='count'&&count<.5))){acc+=dt;while(acc>=1/120){clock+=1/120;cars.forEach(c=>{if(c.ai&&solo)return;if(c===me&&state==='end'){for(const k in keys)keys[k]=0}drive(c,1/120)});if(!solo)collide();if(++tick%4===0){rec.push(cars.flatMap(c=>[c.x,c.z,c.h]));if(rec.length>900)rec.shift()}acc-=1/120}}
  cars.forEach((c,k)=>{const f=rp<0?[c.x+c.vx*acc,c.z+c.vz*acc,c.h]:rec[Math.min(rp|0,rec.length-1)].slice(k*3,k*3+3);c.root.position.set(f[0],0,f[1]);c.root.rotation.y=f[2]});
  const speed=Math.abs(me.vf), skid=Math.abs(me.vl)>4;
  if(skid||(wet&&speed>18))puff(wet?0xaac4e8:0xffffff);if(hit>.15)puff(0xffaa22);if(me.dmg>.5)puff(0x333333);
  smoke.forEach(m=>{m.material.opacity*=.94;m.scale.addScalar(dt*4)});
  if(state==='menu'){const a=now*.00025;camera.position.set(me.x+Math.sin(a)*8,2.6,me.z+Math.cos(a)*8);camera.lookAt(me.x,.8,me.z)}
  else{camH+=wrap(me.h-camH)*(1-Math.exp(-5*dt));
    const h=view>=2?me.h:camH,[dist,y,lat=0]=[[7,2.4],[12,5],[-2.4,.75],[.35,1.08,.36]][view],f=Math.sin(h),g=Math.cos(h),shake=(keys.ShiftLeft&&me.nos>0?.03:0)+hit*.3;
    const X=me.root.position.x,Z=me.root.position.z;camera.position.set(X-f*dist+g*lat+rnd(-shake,shake),y+rnd(-shake,shake),Z-g*dist-f*lat);
    camera.lookAt(X+f*9+g*lat,view===3?.9:1,Z+g*9-f*lat)}
  camera.near=view===3?.15:.6;hit*=.92;blur.uniforms.amt.value=state==='race'?clamp((speed-25)/500,0,.14):0;
  camera.fov=camera.aspect<1?80+Math.min(speed*.15,12):62+Math.min(speed*.25,22);camera.updateProjectionMatrix();
  if(rp>=0){const p=me.root.position;let j=0,bd=1e9;P.forEach((q,i)=>{const d=q.distanceToSquared(p);if(d<bd){bd=d;j=i}});j=((j/40|0)*40+30)%N;camera.position.set(P[j].x+S[j].x*11,2.5,P[j].z+S[j].z*11);camera.lookAt(p.x,.8,p.z);camera.fov=38;camera.updateProjectionMatrix();rp+=dt*15;if(rp>=rec.length)rp=-1}
  sun.position.set(me.x-40,28,me.z+55);sun.target.position.set(me.x,0,me.z);
  if(wet){rain.position.set(camera.position.x,0,camera.position.z);for(let i=1;i<drops.length;i+=6){let y=drops[i]-30*dt;if(y<0)y+=25;drops[i]=y;drops[i+3]=y-.7}rainGeo.attributes.position.needsUpdate=true;if(Math.random()<dt/10)flash=1;flash*=.9;hemi.intensity=1.2+flash*5}
  if(audio){const t=audio.a.currentTime, on=state==='race'||state==='count', set=(p,v)=>p.setTargetAtTime(v,t,.04);
    const rpm=state==='count'&&(keys.ArrowUp||keys.KeyW)?.8:me.rpm;
    audio.osc.forEach(([o,m])=>set(o.frequency,(35+rpm*150)*m));set(audio.lp.frequency,500+rpm*1800);
    const side_=Math.abs((me.x-P[me.idx].x)*S[me.idx].x+(me.z-P[me.idx].z)*S[me.idx].z);set(audio.kerb.gain,on&&side_>9&&speed>5?.8:0);set(audio.whistle.frequency,1500+rpm*4000);set(audio.wg.gain,on&&me.thr?rpm*.012:0);set(audio.thunder.gain,flash*.9);
    if(me.gear!==lastGear){audio.shift.gain.setValueAtTime(.18,t);audio.shift.gain.setTargetAtTime(0,t+.05,.06);lastGear=me.gear}
    set(audio.eg.gain,on?.07:0);set(audio.skid.gain,on?Math.max(skid?.12:0,hit*.6):0);set(audio.wind.gain,on?Math.min(speed/400,.2)+(wet?.08:0):0)}
  if(state!=='menu')hud();
  post?composer.render():renderer.render(scene,camera);
  frames++;if(now-span>2000){const fps=frames*1000/(now-span);$('ver').textContent=`v7.3 · ${Math.round(fps)} fps`;if(span&&fps<40&&ratio>.7){ratio-=.25;resize()}frames=0;span=now}
});

// ---------- install on phone (PWA + Service Worker + native Chrome prompt) ----------
const requestedMode = new URLSearchParams(location.search).get('mode');
if (requestedMode && ['race', 'time', 'free'].includes(requestedMode)) {
  $('mode').value = requestedMode;
}

const installBtn = $('install');
const isStandalone = () =>
  matchMedia('(display-mode: standalone), (display-mode: fullscreen)').matches ||
  window.navigator.standalone === true;

if ('serviceWorker' in navigator && (location.protocol === 'https:' || location.hostname === 'localhost' || location.hostname === '127.0.0.1')) {
  addEventListener('load', () => {
    navigator.serviceWorker.register('./service-worker.js', { scope: './' }).catch((err) => {
      console.warn('Service worker registration failed:', err);
    });
  });
}

let deferredPrompt = null;

if (isStandalone()) {
  installBtn.hidden = true;
}

addEventListener('beforeinstallprompt', (e) => {
  e.preventDefault();
  deferredPrompt = e;
  installBtn.hidden = false;
  installBtn.disabled = false;
  installBtn.textContent = 'تثبيت اللعبة كتطبيق';
});

installBtn.onclick = async () => {
  if (deferredPrompt) {
    installBtn.disabled = true;
    const promptEvent = deferredPrompt;
    deferredPrompt = null;
    try {
      await promptEvent.prompt();
      const { outcome } = await promptEvent.userChoice;
      if (outcome === 'accepted') {
        $('msg').textContent = 'تم بدء تثبيت «سباق الكورنيش» على جهازك.';
        installBtn.hidden = true;
      } else {
        $('msg').textContent = 'يمكنك التثبيت في أي وقت من الزر أو قائمة المتصفح.';
        installBtn.disabled = false;
      }
    } catch {
      installBtn.disabled = false;
    }
    return;
  }

  const isIOS = /iPad|iPhone|iPod/.test(navigator.userAgent) && !window.MSStream;
  if (isIOS) {
    alert('لإضافة اللعبة على الشاشة الرئيسية في iPhone/iPad: اضغط على زر المشاركة ثم اختر «إضافة إلى الشاشة الرئيسية».');
  } else {
    alert('من قائمة ⋮ في Chrome اختر «تثبيت التطبيق» أو «إضافة إلى الشاشة الرئيسية».');
  }
};

addEventListener('appinstalled', () => {
  deferredPrompt = null;
  installBtn.hidden = true;
  $('msg').textContent = 'تم تثبيت اللعبة على الشاشة الرئيسية بنجاح!';
});
window.race={me,cars,VEHICLES,damage,runPhysicsDiagnostics,getTelemetry:()=>({speed:Math.abs(me.vf)*3.6,rpm:me.engineOmega*30/Math.PI,engineTorque:me.engineTorque,idleGovernorTorque:me.idleGovernorTorque,downforce:me.downforce,lift:me.lift,drag:me.dragForce,brakeTempFront:me.brakeTempFront,brakeTempRear:me.brakeTempRear,pitch:me.pitch,roll:me.roll,yawRate:me.w,abs:absEnabled,vehicle:me.spec.name,wheels:me.wheelStates.map(w=>({normalLoad:w.normalLoad,slipAngle:w.slipAngle,slipRatio:w.slipRatio,brakeSlipRatio:w.brakeSlipRatio,temperature:w.temp,wear:w.wear,brakeTemperature:w.brakeTemp,frictionCoefficient:w.frictionCoefficient,absActive:w.absActive,frictionUtilization:w.frictionUtilization}))})};
console.table(runPhysicsDiagnostics());
