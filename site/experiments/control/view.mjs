import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { lightStudio } from '../studio.mjs';

const models = {ur5e:'ur5e', panda:'panda', stance:'g1-balance',hover:'x2', go2:'go2', g1:'g1-flip', balance:'g1-balance'};
const cameras = {
  stance: [[1.95,1.1,1.0],[0,0,.69]],
  hover: [[.85,-1.05,1.44],[0,0,.90]],
  go2: [[.88,-1.05,.68],[0,0,.25]],
  g1: [[3.1,-.85,1.45],[0,.25,.82]],
  balance: [[2.2,-2.7,1.4],[0,0,.8]],
  cartpole: [[1.4,-4,1.5],[0,0,1.1]],
};

function plotLine(color) {
  const line = new THREE.Line(new THREE.BufferGeometry(),new THREE.LineBasicMaterial({color,depthTest:false}));
  line.renderOrder = 2;
  return line;
}

function cartPole() {
  const cart = new THREE.Group();
  const pivot = new THREE.Group();
  const box = new THREE.Mesh(new THREE.BoxGeometry(.3,.2,.16),new THREE.MeshStandardMaterial({color:0x294d72}));
  const rod = new THREE.Mesh(new THREE.CapsuleGeometry(.025,.8,6,16),new THREE.MeshStandardMaterial({color:0x3681aa}));
  rod.rotation.x=Math.PI/2;
  rod.position.z=.4;
  pivot.add(rod);
  cart.position.z=1;
  cart.add(box,pivot);
  return cart;
}

export async function loadVisual(mode) {
  if (mode==='cartpole'||mode==='upright') return cartPole();
  const {scene} = await new GLTFLoader().loadAsync('data/'+models[mode]+'.glb');
  scene.traverse(node=>{
    if (node.isMesh && !node.geometry.attributes.normal) node.geometry.computeVertexNormals();
  });
  return scene;
}

export function freeVisual(root) {
  const resources = new Set();
  root.traverse(node=>{
    if (node.geometry) resources.add(node.geometry);
    if (node.material) {
      resources.add(node.material);
      if (node.material.map) resources.add(node.material.map);
    }
  });
  for (const resource of resources) resource.dispose();
}

export class MotionView {
  constructor(host, mode, robot, cameraPreset = cameras[mode === "upright" ? "cartpole" : mode]) {
    this.mode=mode;
    this.renderer=new THREE.WebGLRenderer({antialias:true});
    this.renderer.setPixelRatio(Math.min(devicePixelRatio,2));
    this.renderer.domElement.setAttribute('aria-label','Drag to orbit. Ctrl + right drag applies force. Ctrl + left drag applies torque.');
    host.replaceChildren(this.renderer.domElement);
    this.scene=new THREE.Scene();
    this.releaseStudio=lightStudio(this.scene,this.renderer);
    this.camera=new THREE.PerspectiveCamera(39,1,.02,60);
    this.camera.up.set(0,0,1);
    this.camera.position.fromArray(cameraPreset[0]);
    this.controls=new OrbitControls(this.camera,this.renderer.domElement);
    this.controls.target.fromArray(cameraPreset[1]);
    this.controls.maxPolarAngle=Math.PI*.49;
    this.controls.minDistance=.35;
    this.controls.maxDistance=9;
    this.controls.update();
    this.robot=robot;
    this.scene.add(robot);
    if (mode === "hover") {
      this.targetAxes = new THREE.AxesHelper(0.22);
      this.targetAxes.position.set(0, 0, 1);
      this.scene.add(this.targetAxes);
    }
    if (mode === "ur5e" || mode === "panda") {
      this.targetAxes = new THREE.AxesHelper(0.12);
      this.targetAxes.material.depthTest = false;
      this.targetAxes.renderOrder = 2;
      if (mode === "panda") {
        this.targetAxes.add(new THREE.Mesh(new THREE.BoxGeometry(.048,.048,.048),
          new THREE.MeshBasicMaterial({color:0xffaf44,transparent:true,opacity:.5,depthWrite:false})));
      }
      this.scene.add(this.targetAxes);
    }
    robot.traverse(node=>{if(node.isMesh)node.castShadow=true;});
    if(mode==='g1'||mode==='cartpole'||mode==='upright'){
      this.ghost=robot.clone(true);
      const pale=new THREE.MeshBasicMaterial({color:0x79b5f3,transparent:true,opacity:.21,depthWrite:false});
      this.ghost.traverse(node=>{if(node.isMesh){node.material=pale;node.castShadow=false;}});
      this.scene.add(this.ghost);
    }
    if(mode==='g1'){
      this.predicted=plotLine(0x416c96);
      this.committed=plotLine(0x802d77);
      this.scene.add(this.predicted,this.committed);
    }
    this.paint=()=>this.renderer.render(this.scene,this.camera);
    this.controls.addEventListener('change',this.paint);
    this.resize=new ResizeObserver(()=>{
      if (!host.clientWidth || !host.clientHeight) return;
      this.camera.aspect=host.clientWidth/host.clientHeight;
      this.camera.updateProjectionMatrix();
      this.renderer.setSize(host.clientWidth,host.clientHeight,false);
      this.paint();
    });
    this.resize.observe(host);
    this.follow=new THREE.Vector3();
  }
  setToolTarget(position, [w,x,y,z]) {
    this.targetAxes.position.fromArray(position);
    this.targetAxes.quaternion.set(x,y,z,w);
  }
  setHoverHeading(heading) { this.targetAxes.rotation.z = heading; }
  pose(root,positions,quaternions,flat){
    for(const node of root.children){
      const id=node.userData.bodyId;
      if(flat){
        node.position.fromArray(positions,3*id);
        const i=4*id;
        node.quaternion.set(quaternions[i+1],quaternions[i+2],quaternions[i+3],quaternions[i]);
      }else{
        node.position.fromArray(positions[id]);
        const [w,x,y,z]=quaternions[id];
        node.quaternion.set(x,y,z,w);
      }
    }
  }
  update(data,d,frame,method,branch=false){
    if(this.mode==='cartpole'||this.mode==='upright'){
      const reference = this.mode === 'upright' ? data.qpos : data[method].x[frame];
      for(const [root,state] of [[this.robot,d.qpos],[this.ghost,reference]]){
        root.position.x=state[0];root.children[1].rotation.y=state[1];
      }
    }else if(this.mode==='g1'){
      const f=data.frames[frame];
      if (branch) this.pose(this.robot,d.xpos,d.xquat,true);
      else this.pose(this.robot,f.body,f.rotation,false);
      this.pose(this.ghost,f.ref,f.refRotation,false);
      const index=Math.min(Math.floor(frame/data.commit),data.windows.length-1);
      if(index!==this.window){
        const path=data.windows[index].map(p=>new THREE.Vector3(...p));
        for(const [line,points] of [[this.predicted,path],[this.committed,path.slice(0,data.commit+1)]]){
          line.geometry.dispose();line.geometry=new THREE.BufferGeometry().setFromPoints(points);
        }
        this.window=index;
      }
    }else if(this.mode==='balance'){
      const r=data[method];
      if (branch) this.pose(this.robot,d.xpos,d.xquat,true);
      else this.pose(this.robot,r.frames[frame],r.rotations[frame],false);
    }else{
      this.pose(this.robot,d.xpos,d.xquat,true);
      if(this.mode==='go2'){
        const next=new THREE.Vector3(d.qpos[0],d.qpos[1],0);
        const delta=next.clone().sub(this.follow);
        this.camera.position.add(delta);this.controls.target.add(delta);this.follow.copy(next);
      }
    }
    this.paint();
  }
  dispose(){
    this.resize.disconnect();this.controls.dispose();this.releaseStudio();
    freeVisual(this.scene);
    this.renderer.dispose();this.renderer.forceContextLoss();this.renderer.domElement.remove();
  }
}

