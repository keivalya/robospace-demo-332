// DragStateManager.js
import * as THREE from 'three';
import { Vector3 } from 'three';
import { setHighlight } from './renderProfile.js';

const TEXT_DECODER = new TextDecoder('utf-8');

export class DragStateManager {
    constructor(scene, renderer, camera, container, controls) {
        this.scene = scene;
        this.renderer = renderer;
        this.camera = camera;
        this.mousePos = new THREE.Vector2();
        this.raycaster = new THREE.Raycaster();
        //this.raycaster.layers.set(1);
        //					this.raycaster.params.Mesh.threshold = 3;
        this.raycaster.params.Line.threshold = 0.1;
        this.grabDistance = 0.0;
        this.active = false;
        this.physicsObject = null;
        this.controls = controls;

        this.arrow = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 0), 15, 0x666666);
        this.arrow.setLength(15, 3, 1);
        this.scene.add(this.arrow);
        //this.residuals.push(arrow);
        this.arrow.line.material.transparent = true;
        this.arrow.cone.material.transparent = true;
        this.arrow.line.material.opacity = 0.5;
        this.arrow.cone.material.opacity = 0.5;
        this.arrow.visible = false;

        this.previouslySelected = null;
        this.higlightColor = 0xff0000;  // 0x777777

        this.localHit = new Vector3();
        this.worldHit = new Vector3();
        this.currentWorld = new Vector3();

        container.addEventListener( 'pointerdown', this.onPointer.bind(this), true );
        document.addEventListener( 'pointermove', this.onPointer.bind(this), true );
        document.addEventListener( 'pointerup'  , this.onPointer.bind(this), true );
        document.addEventListener( 'pointerout' , this.onPointer.bind(this), true );
        container.addEventListener( 'dblclick', this.onPointer.bind(this), false );
    }
    updateRaycaster(x, y) {
        var rect = this.renderer.domElement.getBoundingClientRect();
        this.mousePos.x =  ((x - rect.left) / rect.width) * 2 - 1;
        this.mousePos.y = -((y - rect.top) / rect.height) * 2 + 1;
        this.raycaster.setFromCamera(this.mousePos, this.camera);
    }
    start(x, y) {
        this.physicsObject = null;
        this.updateRaycaster(x, y);
        let intersects = this.raycaster.intersectObjects(this.scene.children);
        for (let i = 0; i < intersects.length; i++) {
            let obj = intersects[i].object;
            if (obj.bodyID && obj.bodyID > 0) {
                this.physicsObject = obj;
                this.grabDistance = intersects[0].distance;
                let hit = this.raycaster.ray.origin.clone();
                hit.addScaledVector(this.raycaster.ray.direction, this.grabDistance);
                this.arrow.position.copy(hit);
                //this.physicsObject.startGrab(hit);
                this.active = true;
                this.controls.enabled = false;
                this.localHit = obj.worldToLocal(hit.clone());
                this.worldHit.copy(hit);
                this.currentWorld.copy(hit);
                this.arrow.visible = true;
                break;
            }
        }
    }
    move(x, y) {
        if (this.active) {
            this.updateRaycaster(x, y);
            let hit = this.raycaster.ray.origin.clone();
            hit.addScaledVector(this.raycaster.ray.direction, this.grabDistance);
            this.currentWorld.copy(hit);

            this.update();

            if (this.physicsObject != null) {
                //this.physicsObject.moveGrabbed(hit);
            }
        }
    }
    update() {
        if (this.worldHit && this.localHit && this.currentWorld && this.arrow && this.physicsObject) {
            this.worldHit.copy(this.localHit);
            this.physicsObject.localToWorld(this.worldHit);
            this.arrow.position.copy(this.worldHit);
            this.arrow.setDirection(this.currentWorld.clone().sub(this.worldHit).normalize());
            this.arrow.setLength(this.currentWorld.clone().sub(this.worldHit).length());
        }
    }
    end(evt) {
        //this.physicsObject.endGrab();
        this.physicsObject = null;

        this.active = false;
        this.controls.enabled = true;
        //this.controls.onPointerUp(evt);
        this.arrow.visible = false;
        this.mouseDown = false;
    }
    /**
     * Drops every reference to the current scene's meshes. Called when a scene is
     * replaced.
     *
     * end() is not enough on its own: it leaves previouslySelected pointing at a
     * mesh whose geometry and material have just been disposed, and the dblclick
     * branch in onPointer then writes to `.material.emissive` on it. physicsObject
     * is the worse one — its bodyID indexes the *old* model, so the render loop
     * applies a force to whatever body now sits at that index, or reads an
     * out-of-range mass and drives the whole simulation to NaN.
     */
    reset() {
        this.end();
        this.previouslySelected = null;
        this.doubleClick = false;
    }
    onPointer(evt) {
        if (evt.type == "pointerdown") {
            this.start(evt.clientX, evt.clientY);
            this.mouseDown = true;
        } else if (evt.type == "pointermove" && this.mouseDown) {
            if (this.active) { this.move(evt.clientX, evt.clientY); }
        } else if (evt.type == "pointerup" /*|| evt.type == "pointerout"*/) {
            this.end(evt);
        }
        if (evt.type == "dblclick") {
            this.start(evt.clientX, evt.clientY);
            this.doubleClick = true;
            if (this.physicsObject) {
                if (this.physicsObject == this.previouslySelected) {
                    setHighlight(this.physicsObject.material, null);
                    this.previouslySelected = null;
                } else {
                    if (this.previouslySelected) {
                        setHighlight(this.previouslySelected.material, null);
                    }
                    setHighlight(this.physicsObject.material, this.higlightColor);
                    this.previouslySelected = this.physicsObject;
                }
            } else {
                if (this.previouslySelected) {
                    setHighlight(this.previouslySelected.material, null);
                    this.previouslySelected = null;
                }
            }
            this.notifySelectionChange();
        }
    }

    getSelectedBodyName() {
        if (!this.previouslySelected || !window._roboDemo?.model) return null;
        const bodyID = this.previouslySelected.bodyID;
        if (typeof bodyID !== 'number' || bodyID < 0) return null;
        const model = window._roboDemo.model;
        if (model.name_bodyadr && bodyID < model.nbody) {
            const addr = model.name_bodyadr[bodyID];
            if (Number.isInteger(addr) && addr >= 0 && addr < model.names.length) {
                return TEXT_DECODER.decode(model.names.subarray(addr)).split('\0')[0] || `body_${bodyID}`;
            }
        }
        return `body_${bodyID}`;
    }

    notifySelectionChange() {
        const bodyName = this.getSelectedBodyName();
        if (bodyName) {
            if (typeof window.pythonOutput === 'function') {
                window.pythonOutput(`\n📍 3D Inspection: Selected body '${bodyName}'`);
                window.pythonOutput(`   Python snippet: body_pos('${bodyName}')`);
            }
            if (window._roboDemo?.parentBridge?.postMessage) {
                window._roboDemo.parentBridge.postMessage({
                    type: 'INSPECT_BODY',
                    bodyName,
                    bodyID: this.previouslySelected?.bodyID
                });
            }
        }
    }
}
