import QtQuick
import QtQuick3D
import QtQuick3D.Helpers

Node {
    id: trail
    // Points are measured positions in metres, expressed as (east, up, south).
    property var anchor: null
    property var tip: null
    property var chunks: []
    property int segmentCount: 0
    property bool hasPoints: false
    property vector3d minimum: Qt.vector3d(0, 0, 0)
    property vector3d maximum: Qt.vector3d(0, 0, 0)
    property color stroke: "#52e5bb"
    property bool batching: false
    onBatchingChanged: {
        if (batching) return
        if (chunks.length && segmentCount % 128) {
            const last = chunks[chunks.length - 1]
            last.geometry.positions = last.vertices
        }
        tipMesh.positions = anchor !== null && tip !== null ? strip(anchor, tip) : []
    }

    DefaultMaterial {
        id: ink
        lighting: DefaultMaterial.NoLighting
        cullMode: Material.NoCulling
        diffuseColor: trail.stroke
    }
    // Crossed ribbons stay visible from the top and side on graphics backends
    // that only support one-pixel line primitives.
    function strip(a, b) {
        const delta = b.minus(a)
        if (delta.length() < 0.0001) return []
        const dir = delta.normalized()
        const axis = Math.abs(dir.y) < 0.9 ? Qt.vector3d(0, 1, 0) : Qt.vector3d(1, 0, 0)
        const side = dir.crossProduct(axis).normalized().times(0.012)
        const other = dir.crossProduct(side)
        const vertices = []
        for (const width of [side, other]) {
            const a0 = a.minus(width), a1 = a.plus(width)
            const b0 = b.minus(width), b1 = b.plus(width)
            vertices.push(a0, a1, b0, b0, a1, b1)
        }
        return vertices
    }
    Component {
        id: batchFactory
        Model {
            property var vertices: []
            geometry: ProceduralMesh { primitiveMode: ProceduralMesh.Triangles }
            materials: [ink]
        }
    }
    Model {
        geometry: ProceduralMesh { id: tipMesh; primitiveMode: ProceduralMesh.Triangles }
        materials: [ink]
    }
    function commit(vertices) {
        if (!vertices.length) return
        // Completed batches retain their GPU geometry and are never rebuilt.
        if (segmentCount % 128 === 0) chunks.push(batchFactory.createObject(trail))
        const batch = chunks[chunks.length - 1]
        batch.vertices.push(...vertices)
        ++segmentCount
        if (!batching || segmentCount % 128 === 0) batch.geometry.positions = batch.vertices
        if (segmentCount % 128 === 0) batch.vertices = []
    }
    function previewPoint(p) {
        if (anchor === null) return
        tip = p
        tipMesh.positions = strip(anchor, p)
    }
    function appendPoint(p) {
        if (anchor !== null && tip !== null && anchor.fuzzyEquals(p, 0.000001) && tip.fuzzyEquals(p, 0.000001)) return
        if (!hasPoints) {
            minimum = maximum = p
            hasPoints = true
        } else {
            minimum = Qt.vector3d(Math.min(minimum.x, p.x), Math.min(minimum.y, p.y), Math.min(minimum.z, p.z))
            maximum = Qt.vector3d(Math.max(maximum.x, p.x), Math.max(maximum.y, p.y), Math.max(maximum.z, p.z))
        }
        tip = p
        if (anchor === null) {
            anchor = p
            return
        }
        if (p.minus(anchor).length() >= 0.05) {
            commit(strip(anchor, p))
            anchor = p
            if (!batching) tipMesh.positions = []
        } else if (!batching) {
            tipMesh.positions = strip(anchor, p)
        }
    }
    function breakLine() {
        if (anchor !== null && tip !== null) commit(strip(anchor, tip))
        tipMesh.positions = []
        anchor = tip = null
    }
    function clearTrail() {
        for (const batch of chunks) {
            batch.visible = false
            batch.destroy()
        }
        chunks = []
        segmentCount = 0
        tipMesh.positions = []
        anchor = tip = null
        hasPoints = false
        minimum = maximum = Qt.vector3d(0, 0, 0)
    }
}
