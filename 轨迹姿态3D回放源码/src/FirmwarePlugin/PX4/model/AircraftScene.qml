import QtQuick
import QtQuick3D

Item {
    id: scene
    property quaternion orientation: Qt.quaternion(1, 0, 0, 0)
    property bool positionActive: false
    property bool showTrail: true
    property bool showReference: false
    property bool batchingTrails: false
    property bool overview: false
    readonly property bool measuredExtent: showTrail && path.hasPoints
    readonly property bool referenceExtent: showReference && reference.hasPoints
    readonly property bool fitTrail: overview && positionActive && (measuredExtent || referenceExtent)
    function extent(a, b, minimum) {
        if (!measuredExtent) return b
        if (!referenceExtent) return a
        const pick = minimum ? Math.min : Math.max
        return Qt.vector3d(pick(a.x, b.x), pick(a.y, b.y), pick(a.z, b.z))
    }
    readonly property vector3d trailMin: extent(path.minimum, reference.minimum, true)
    readonly property vector3d trailMax: extent(path.maximum, reference.maximum, false)
    property int attitudeBlendMs: 0
    property int positionBlendMs: 0
    property vector3d displayedMetres: Qt.vector3d(0, 0, 0)
    property bool moving: false
    property real originHeight: 0
    property real measuredHeight: NaN
    // The CAD mesh was baked at 0.155 scene units per millimetre.
    readonly property real unitsPerMetre: 155
    readonly property real groundY: positionActive ? -originHeight * unitsPerMetre :
                                   Number.isFinite(measuredHeight) ? -measuredHeight * unitsPerMetre : -108
    readonly property real groundDistance: Math.abs(cameraFocus.y - groundY)
    readonly property vector3d modelOffset: positionActive ?
        displayedMetres.times(unitsPerMetre) : Qt.vector3d(0, 0, 0)
    function sceneMetres(neu) { return Qt.vector3d(neu.y, neu.z, -neu.x) }
    onDisplayedMetresChanged: if (moving) path.previewPoint(displayedMetres)
    Vector3dAnimation {
        id: move
        target: scene
        property: "displayedMetres"
        onFinished: {
            if (scene.moving) {
                scene.moving = false
                path.appendPoint(scene.displayedMetres)
            }
        }
    }
    function finishMove() {
        if (!moving) return
        moving = false
        move.stop()
        displayedMetres = move.to
        path.appendPoint(displayedMetres)
    }
    function addTrailPoint(neu) {
        finishMove()
        const point = sceneMetres(neu)
        if (positionActive && positionBlendMs > 0 && path.anchor !== null && point.minus(displayedMetres).length() > 0.0001) {
            move.from = displayedMetres
            move.to = point
            move.duration = positionBlendMs
            moving = true
            move.start()
        } else {
            displayedMetres = point
            path.appendPoint(point)
        }
    }
    function breakTrail() { finishMove(); path.breakLine() }
    function addReference(neu) { reference.appendPoint(sceneMetres(neu)) }
    function breakReference() { reference.breakLine() }
    function clearReference() { reference.clearTrail() }
    function clearTrail() {
        moving = false
        move.stop()
        displayedMetres = Qt.vector3d(0, 0, 0)
        path.clearTrail()
        reference.clearTrail()
    }
    property vector3d panOffset: Qt.vector3d(0, 0, 0)
    readonly property vector3d cameraFocus: trackingCenter.plus(panOffset)
    readonly property vector3d trackingCenter: {
        if (fitTrail) return trailMin.plus(trailMax).times(0.5 * unitsPerMetre)
        // Keep the camera still for small displacements and follow longer flights.
        const travel = modelOffset.length()
        const margin = distance * 0.12
        return travel > margin ? modelOffset.times((travel - margin) / travel) : Qt.vector3d(0, 0, 0)
    }
    readonly property real defaultDistance: 345
    readonly property real modelRadius: 137
    readonly property real tanHalfFov: Math.tan(21 * Math.PI / 180)
    readonly property real framingDistance: {
        if (!fitTrail) return positionActive ? distance * 1.55 : distance
        const radius = trailMax.minus(trailMin).length() * unitsPerMetre / 2 + modelRadius
        const aspect = Math.max(1, width) / Math.max(1, height)
        const halfFov = Math.atan(tanHalfFov * Math.min(1, aspect))
        return radius / Math.sin(halfFov) * 1.10 * distance / defaultDistance
    }
    // At close range, tighten the lens so the camera does not pass through the aircraft.
    readonly property real cameraDistance: Math.max(modelRadius * 1.5, framingDistance)
    readonly property real halfViewHeight: framingDistance * tanHalfFov
    readonly property real gridStep: unitsPerMetre / 2
    readonly property real gridX: Math.round(cameraFocus.x / gridStep)
    readonly property real gridZ: Math.round(cameraFocus.z / gridStep)
    property real azimuth: 138
    property real elevation: 26
    property real distance: defaultDistance

    function zoomBy(delta) {
        const factor = Math.exp(-delta)
        const nextSpan = framingDistance * factor
        // The renderer stores the projection and depth calculations as floats.
        if (nextSpan > 0 && Number.isFinite(Math.fround(1 / nextSpan)) &&
                Number.isFinite(Math.fround(nextSpan * nextSpan))) distance *= factor
    }
    function panBy(dx, dy) {
        const unitsPerPixel = 2 * halfViewHeight / Math.max(1, height)
        const screenDelta = Qt.vector3d(-dx * unitsPerPixel, dy * unitsPerPixel, 0)
        panOffset = panOffset.plus(eye.mapDirectionToScene(screenDelta))
    }
    function resetFraming() {
        panOffset = Qt.vector3d(0, 0, 0)
        distance = defaultDistance
    }
    onOverviewChanged: resetFraming()

    function setView(az, el) {
        azimuth = az
        elevation = el
        resetFraming()
    }

    View3D {
        id: view
        objectName: "aircraftViewport"
        anchors.fill: parent
        camera: eye
        environment: SceneEnvironment {
            backgroundMode: SceneEnvironment.Color
            clearColor: "#14212a"
            antialiasingMode: SceneEnvironment.MSAA
            antialiasingQuality: SceneEnvironment.Medium
        }
        Node {
            position: scene.cameraFocus
            eulerRotation.y: scene.azimuth
            Node {
                eulerRotation.x: -scene.elevation
                PerspectiveCamera {
                    id: eye
                    z: scene.cameraDistance
                    fieldOfViewOrientation: PerspectiveCamera.Vertical
                    fieldOfView: 2 * Math.atan(scene.halfViewHeight / scene.cameraDistance) * 180 / Math.PI
                    clipNear: Math.max(1, scene.cameraDistance / 1000)
                    clipFar: Math.max(1600, scene.cameraDistance * 3 + scene.groundDistance * 5)
                }
            }
        }
        DirectionalLight { eulerRotation: Qt.vector3d(-52, -25, 0); brightness: 1.35; ambientColor: "#767e86" }
        DirectionalLight { eulerRotation: Qt.vector3d(24, 145, 0); brightness: 0.65 }

        DefaultMaterial { id: gridMat; lighting: DefaultMaterial.NoLighting; diffuseColor: scene.positionActive ? "#425963" : "#283944"; opacity: scene.positionActive ? 0.50 : 1 }
        DefaultMaterial { id: northMat; lighting: DefaultMaterial.NoLighting; diffuseColor: "#568c88"; opacity: scene.positionActive ? 0.72 : 1 }
        DefaultMaterial { id: eastMat; lighting: DefaultMaterial.NoLighting; diffuseColor: "#566e7b"; opacity: scene.positionActive ? 0.72 : 1 }
        FlightTrail {
            id: path
            objectName: "flightTrail"
            batching: scene.batchingTrails
            scale: Qt.vector3d(scene.unitsPerMetre, scene.unitsPerMetre, scene.unitsPerMetre)
            visible: scene.showTrail && scene.positionActive
        }
        FlightTrail {
            id: reference
            objectName: "referenceTrail"
            batching: scene.batchingTrails
            stroke: "#dca8ff"
            scale: path.scale
            visible: scene.positionActive && scene.showReference
            Model {
                objectName: "referencePoint"
                visible: reference.tip !== null
                position: reference.tip ?? Qt.vector3d(0, 0, 0)
                source: "#Sphere"
                scale: Qt.vector3d(0.0010, 0.0010, 0.0010)
                materials: DefaultMaterial { lighting: DefaultMaterial.NoLighting; diffuseColor: reference.stroke }
            }
        }
        Node {
            id: grid
            objectName: "referenceGrid"
            x: scene.gridX * scene.gridStep
            z: scene.gridZ * scene.gridStep
            y: scene.groundY
            Model {
                id: ground
                objectName: "zeroHeightGround"
                source: "#Rectangle"
                eulerRotation.x: -90
                // Keep metre-wide texture repeats aligned with world coordinates as the camera moves.
                readonly property real metres: 2 * Math.ceil(Math.max(8,
                    (2 * scene.cameraDistance + 3 * scene.groundDistance) / scene.unitsPerMetre))
                x: Math.round(grid.x / scene.unitsPerMetre) * scene.unitsPerMetre - grid.x
                z: Math.round(grid.z / scene.unitsPerMetre) * scene.unitsPerMetre - grid.z
                scale: Qt.vector3d(metres * scene.unitsPerMetre / 100, metres * scene.unitsPerMetre / 100, 1)
                materials: DefaultMaterial {
                    lighting: DefaultMaterial.NoLighting
                    cullMode: Material.NoCulling
                    opacity: 0.82
                    diffuseMap: Texture {
                        source: "ground.png"
                        tilingModeHorizontal: Texture.Repeat
                        tilingModeVertical: Texture.Repeat
                        scaleU: ground.metres
                        scaleV: ground.metres
                        generateMipmaps: true
                        mipFilter: Texture.Linear
                    }
                }
            }
            Repeater3D {
                model: 17
                delegate: Model {
                    required property int index
                    source: "#Cube"
                    readonly property bool northAxis: scene.gridX + index === 8
                    x: (index - 8) * scene.gridStep
                    scale: Qt.vector3d(northAxis ? 0.008 : 0.004, 0.002, 16 * scene.gridStep / 100)
                    materials: [northAxis ? northMat : gridMat]
                }
            }
            Repeater3D {
                model: 17
                delegate: Model {
                    required property int index
                    source: "#Cube"
                    readonly property bool eastAxis: scene.gridZ + index === 8
                    z: (index - 8) * scene.gridStep
                    scale: Qt.vector3d(16 * scene.gridStep / 100, 0.002, eastAxis ? 0.008 : 0.004)
                    materials: [eastAxis ? eastMat : gridMat]
                }
            }
        }
        Node {
            id: projection
            readonly property real height: scene.modelOffset.y - grid.y
            visible: scene.positionActive
            x: scene.modelOffset.x
            y: grid.y
            z: scene.modelOffset.z
            Model {
                source: "#Cube"
                visible: Math.abs(projection.height) > 1
                y: projection.height / 2
                scale: Qt.vector3d(0.011, Math.abs(projection.height) / 100, 0.011)
                materials: [northMat]
            }
            Model {
                source: "#Cylinder"
                scale: Qt.vector3d(0.055, 0.005, 0.055)
                materials: [northMat]
            }
        }
        Node {
            objectName: "aircraftBody"
            position: scene.modelOffset
            rotation: scene.orientation
            Behavior on rotation {
                enabled: scene.attitudeBlendMs > 0
                QuaternionAnimation { type: QuaternionAnimation.Slerp; duration: scene.attitudeBlendMs }
            }
            Model {
                source: "front.mesh"
                materials: [PrincipledMaterial { baseColor: "#f0a15f"; roughness: 0.70 }]
            }
            Model {
                source: "aft.mesh"
                materials: [PrincipledMaterial { baseColor: "#c3d7dc"; roughness: 0.66 }]
            }
            Model {
                source: "frame.mesh"
                materials: [PrincipledMaterial { baseColor: "#8fa4af"; roughness: 0.60 }]
            }
        }
    }

    Item {
        width: 78; height: 78
        anchors { right: parent.right; bottom: parent.bottom; rightMargin: 20; bottomMargin: 42 }
        Rectangle { anchors.fill: parent; radius: width / 2; color: "#182a34"; border.color: "#3c525e" }
        Repeater {
            model: ["N", "E", "S", "W"]
            Text {
                required property int index
                required property string modelData
                readonly property real bearing: (scene.azimuth + index * 90) * Math.PI / 180
                x: 39 + 26 * Math.sin(bearing) - width / 2
                y: 39 - 26 * Math.cos(bearing) - height / 2
                text: modelData; font.pixelSize: 13; font.bold: index === 0
                color: index === 0 ? "#76dfcb" : "#a3b7c0"
            }
        }
        Rectangle { anchors.centerIn: parent; width: 4; height: 4; radius: 2; color: "#adc3ca" }
    }
    MouseArea {
        anchors.fill: parent
        acceptedButtons: Qt.LeftButton | Qt.MiddleButton
        cursorShape: (pressedButtons & Qt.MiddleButton) ? Qt.ClosedHandCursor : Qt.ArrowCursor
        property real lastX
        property real lastY
        onPressed: (e) => { lastX = e.x; lastY = e.y }
        onPositionChanged: (e) => {
            if (!pressed) return
            const dx = e.x - lastX, dy = e.y - lastY
            if (pressedButtons & Qt.MiddleButton) {
                scene.panBy(dx, dy)
            } else if (pressedButtons & Qt.LeftButton) {
                scene.azimuth -= dx * 0.45
                scene.elevation = Math.max(-80, Math.min(90, scene.elevation + dy * 0.45))
            }
            lastX = e.x
            lastY = e.y
        }
        onWheel: (e) => {
            const delta = e.pixelDelta.y ? e.pixelDelta.y / 240 : e.angleDelta.y / 1000
            if (!delta) { e.accepted = false; return }
            scene.zoomBy(delta)
            e.accepted = true
        }
    }
}
