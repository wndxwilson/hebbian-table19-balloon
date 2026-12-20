import * as T from 'three'

// Some embedded browsers disable WebGL. Project the same meshes, joints and
// camera to canvas there, with flat shading and back-to-front face ordering.
export function canvasViewer(canvas) {
  const ctx = canvas.getContext('2d')
  const sun = new T.Vector3(.65,-.35,1).normalize()
  const view = new T.Matrix4(), projection = new T.Matrix4()
  const normal = new T.Vector3(), edge = new T.Vector3()
  const color = new T.Color()
  function setSize(width,height) {
    canvas.width = width
    canvas.height = height
    ctx.setTransform(width/2,0,0,-height/2,width/2,height/2)
    ctx.lineJoin = 'round'
    ctx.lineWidth = 1.45/width
  }
  function render(scene,camera) {
    scene.updateMatrixWorld()
    camera.updateMatrixWorld()
    view.multiplyMatrices(camera.projectionMatrix,camera.matrixWorldInverse)
    ctx.clearRect(-1,-1,2,2)
    ctx.strokeStyle = '#8a9db82e'
    ctx.beginPath()
    for (let i=-9; i<=9; i++) {
      for (const axis of [0,1]) {
        const p = new T.Vector3().setComponent(axis,i*.05)
        const a = p.clone().setComponent(1-axis,-.45).applyMatrix4(view)
        const b = p.setComponent(1-axis,.45).applyMatrix4(view)
        ctx.moveTo(a.x,a.y)
        ctx.lineTo(b.x,b.y)
      }
    }
    ctx.stroke()
    const faces = []
    scene.traverseVisible(node => {
      if (!node.isMesh || node.material.isShaderMaterial || node.material.isShadowMaterial) return
      const {geometry, material} = node
      const pos = geometry.getAttribute('position'), index = geometry.index
      const local = [], projected = []
      projection.multiplyMatrices(view,node.matrixWorld)
      for (let i=0; i<pos.count; i++) {
        const p = new T.Vector3().fromBufferAttribute(pos,i)
        local.push(p)
        projected.push(p.clone().applyMatrix4(projection))
      }
      for (let i=0; i<index.count; i+=3) {
        const ia = index.getX(i), ib = index.getX(i+1), ic = index.getX(i+2)
        const a = projected[ia], b = projected[ib], c = projected[ic]
        if ((b.x-a.x)*(c.y-a.y) <= (c.x-a.x)*(b.y-a.y) || Math.max(a.z,b.z,c.z)>1) continue
        normal.subVectors(local[ib],local[ia]).cross(edge.subVectors(local[ic],local[ia])).transformDirection(node.matrixWorld)
        const light = material.isMeshBasicMaterial ? 1 : .58 + .82*Math.max(0,normal.dot(sun))
        color.copy(material.color).multiplyScalar(light)
        if (material.color.r < .05 && material.isMeshStandardMaterial) color.addScalar(.042)
        faces.push({a,b,c,z:a.z+b.z+c.z,fill:color.getStyle(),alpha:material.opacity})
      }
    })
    faces.sort((a,b)=>b.z-a.z)
    for (const {a,b,c,fill,alpha} of faces) {
      ctx.fillStyle = ctx.strokeStyle = fill
      ctx.globalAlpha = alpha
      ctx.beginPath()
      ctx.moveTo(a.x,a.y)
      ctx.lineTo(b.x,b.y)
      ctx.lineTo(c.x,c.y)
      ctx.closePath()
      ctx.fill()
      if (alpha === 1) ctx.stroke()
    }
    ctx.globalAlpha = 1
  }
  return {setSize,render}
}
