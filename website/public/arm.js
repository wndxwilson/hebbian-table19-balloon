import * as T from 'three'
import { STLLoader } from 'three/addons/loaders/STLLoader.js'

const names = ['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper']
const vector = value => value.split(/\s+/).map(Number)
function place(object, element) {
  const origin = element.querySelector('origin')
  if (origin) {
    object.position.fromArray(vector(origin.getAttribute('xyz')))
    object.rotation.set(...vector(origin.getAttribute('rpy')), 'ZYX')
  }
  return object
}

export async function loadArm(scene, joints, color=0xff6018) {
  const xml = await (await fetch('/assets/robot-soft-gripper-camera.urdf')).text()
  const robot = new DOMParser().parseFromString(xml, 'application/xml')
  const links = new Map()
  const loader = new STLLoader()
  const meshes = new Map()
  const pending = []
  for (const link of robot.querySelectorAll('robot > link')) {
    const group = new T.Group()
    links.set(link.getAttribute('name'), group)
    for (const v of link.querySelectorAll('visual')) {
      const file = v.querySelector('mesh')?.getAttribute('filename')
      if (file && !meshes.has(file)) meshes.set(file, loader.loadAsync('/assets/' + file))
      const dark = !file || /sts3215|finger|camera_mount/.test(file)
      const geometry = file ? meshes.get(file) : new T.BoxGeometry(...vector(v.querySelector('box').getAttribute('size')))
      pending.push(Promise.resolve(geometry).then(shape => {
        const part = new T.Mesh(shape,new T.MeshStandardMaterial({color:dark ? 0x30343b : color, roughness:.56}))
        part.castShadow = part.receiveShadow = true
        group.add(place(part,v))
      }))
    }
  }
  for (const joint of robot.querySelectorAll('robot > joint')) {
    const link = tag => links.get(joint.querySelector(tag).getAttribute('link'))
    const mount = place(new T.Group(),joint)
    link('parent').add(mount)
    const child = link('child')
    mount.add(child)
    if (joint.getAttribute('type') === 'fixed') continue
    const limit = joint.querySelector('limit')
    joints[names.indexOf(joint.getAttribute('name'))] = {
      child, axis:new T.Vector3(...vector(joint.querySelector('axis').getAttribute('xyz'))),
      min:Number(limit.getAttribute('lower')), max:Number(limit.getAttribute('upper'))
    }
  }
  await Promise.all(pending)
  scene.add(links.get('base_link'))
  return links.get('gripper_frame_link')
}
