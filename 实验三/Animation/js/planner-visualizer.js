import * as THREE from 'three';
import { setJointValue } from './urdf-model.js';

/** 将五关节弧度位形经真实场景树正运动学转换为 TCP 世界坐标。 */
export function createPlannerVisualizer(scene, api) {
  const group = new THREE.Group();
  group.name = '组员A · 规划可视化';
  scene.add(group);
  const layers = { search: new THREE.Group(), path: new THREE.Group(), collision: new THREE.Group(), inflation: new THREE.Group() };
  for (const layer of Object.values(layers)) group.add(layer);
  const point = new THREE.Vector3();

  function tcpAt(q) {
    if (!Array.isArray(q) || q.length !== api.joints.length || !q.every(Number.isFinite)) return null;
    const saved = api.joints.map((joint) => joint.angle);
    try {
      for (let i = 0; i < q.length; i += 1) setJointValue(api.joints[i], q[i]);
      api.robot.updateMatrixWorld(true);
      return api.tcp.getWorldPosition(point).clone();
    } finally {
      for (let i = 0; i < saved.length; i += 1) setJointValue(api.joints[i], saved[i]);
      api.robot.updateMatrixWorld(true);
    }
  }

  function empty(layer) {
    while (layer.children.length) {
      const child = layer.children[0];
      layer.remove(child);
      child.geometry?.dispose();
      const materials = Array.isArray(child.material) ? child.material : [child.material];
      materials.forEach((material) => material?.dispose());
    }
  }

  function lineSegments(points, color, opacity = 1) {
    if (points.length < 2) return null;
    const geometry = new THREE.BufferGeometry().setFromPoints(points);
    return new THREE.LineSegments(geometry, new THREE.LineBasicMaterial({ color, transparent: opacity < 1, opacity, depthTest: false }));
  }

  function renderTree(tree, options = {}) {
    empty(layers.search);
    if (!Array.isArray(tree) || !tree.length) return;
    const color = options.color ?? 0x58b8ff;
    if (Array.isArray(tree[0])) {
      const positions = tree.map(tcpAt).filter(Boolean);
      if (!positions.length) return;
      const geometry = new THREE.BufferGeometry().setFromPoints(positions);
      layers.search.add(new THREE.Points(geometry, new THREE.PointsMaterial({ color, size: 0.055, sizeAttenuation: true, depthTest: false })));
      return;
    }
    const positions = tree.map((node) => tcpAt(node?.q));
    const edges = [];
    tree.forEach((node, index) => {
      if (Number.isInteger(node?.parent) && node.parent >= 0 && node.parent < tree.length && node.parent !== index && positions[index] && positions[node.parent]) {
        edges.push(positions[node.parent], positions[index]);
      }
    });
    const lines = lineSegments(edges, color, 0.48);
    if (lines) layers.search.add(lines);
  }

  function renderPath(pathQ, options = {}) {
    empty(layers.path);
    if (!Array.isArray(pathQ)) return;
    const positions = pathQ.map(tcpAt).filter(Boolean);
    if (positions.length < 2) return;
    const geometry = new THREE.BufferGeometry().setFromPoints(positions);
    const color = options.ok === false ? 0xff6271 : 0x59e2a3;
    layers.path.add(new THREE.Line(geometry, new THREE.LineBasicMaterial({ color, linewidth: 2, depthTest: false })));
    const end = new THREE.Mesh(new THREE.SphereGeometry(0.045, 12, 8), new THREE.MeshBasicMaterial({ color, depthTest: false }));
    end.position.copy(positions.at(-1));
    layers.path.add(end);
  }

  function highlightCollision(point3D) {
    empty(layers.collision);
    const v = point3D?.isVector3 ? point3D : Array.isArray(point3D)
      ? new THREE.Vector3(...point3D) : point3D && new THREE.Vector3(point3D.x, point3D.y, point3D.z);
    if (!v || ![v.x, v.y, v.z].every(Number.isFinite)) return;
    const marker = new THREE.Mesh(new THREE.SphereGeometry(0.075, 16, 12), new THREE.MeshBasicMaterial({ color: 0xff485a, depthTest: false }));
    marker.position.copy(v);
    layers.collision.add(marker);
  }

  function renderInflation(obstacles = [], margin = 0.03) {
    empty(layers.inflation);
    for (const obs of obstacles) {
      if (!['box', 'cylinder', 'sphere'].includes(obs.type)) continue;
      const extra = (Number(obs.margin) || 0) + margin;
      let geometry;
      if (obs.type === 'box') {
        const s = Array.isArray(obs.size) ? obs.size : [obs.size?.x, obs.size?.y, obs.size?.z];
        if (!s.every(Number.isFinite)) continue;
        geometry = new THREE.BoxGeometry(s[0] + 2 * extra, s[1] + 2 * extra, s[2] + 2 * extra);
      } else if (obs.type === 'cylinder') {
        geometry = new THREE.CylinderGeometry((obs.radius || 0) + extra, (obs.radius || 0) + extra, (obs.height || 0) + 2 * extra, 24);
      } else geometry = new THREE.SphereGeometry((obs.radius || 0) + extra, 20, 12);
      const mesh = new THREE.Mesh(geometry, new THREE.MeshBasicMaterial({ color: 0xffb45c, transparent: true, opacity: 0.16, depthWrite: false, side: THREE.DoubleSide }));
      const p = obs.position;
      if (Array.isArray(p)) mesh.position.set(p[0], p[1], p[2]);
      else if (p) mesh.position.set(p.x, p.y, p.z);
      layers.inflation.add(mesh);
    }
  }

  function clear() { Object.values(layers).forEach(empty); }
  return {
    renderTree, renderPath, highlightCollision, renderInflation, clear,
    setVisible(name, visible) { if (layers[name]) layers[name].visible = Boolean(visible); },
    dispose() { clear(); scene.remove(group); },
  };
}
