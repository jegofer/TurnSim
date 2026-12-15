/**
 * Cliente de cálculo asíncrono para TurnSim / OSPA mediante Web Worker
 * Ejecuta la integración cinemática, envolventes y colisiones en un hilo secundario
 * evitando cualquier bloqueo del renderizado 2D/3D o la interfaz de usuario.
 *
 * Dispone de cancelación por identificador monótono (requestId) y repliegue síncrono
 * transparente si Worker o Blob no están disponibles en el entorno.
 */

import { buildCompleteSimulationResult } from "./envelope.js";
import { evaluateObstacleInterferences } from "./collisions.js";
import { INLINE_WORKER_SOURCE } from "./worker_source.js";

export class EngineWorkerClient {
  constructor() {
    this.worker = null;
    this.activeRequestId = 0;
    this._activeByAction = { RECOMPUTE_ALL: 0, RECOMPUTE_INTERFERENCES: 0 };
    this.isWorkerReady = false;
    this._callbacks = new Map();
    this._initWorker();
  }

  _initWorker() {
    if (
      typeof window === "undefined" ||
      typeof Worker === "undefined" ||
      typeof Blob === "undefined" ||
      typeof URL === "undefined" ||
      !INLINE_WORKER_SOURCE
    ) {
      this.isWorkerReady = false;
      return;
    }
    try {
      const blob = new Blob([INLINE_WORKER_SOURCE], { type: "application/javascript" });
      this._blobUrl = URL.createObjectURL(blob);
      this.worker = new Worker(this._blobUrl);
      this.worker.onmessage = (e) => this._handleMessage(e);
      this.worker.onerror = (err) => {
        console.warn("Advertencia en Worker TurnSim. Activando repliegue síncrono:", err);
        this.isWorkerReady = false;
        this._callbacks.clear();
        if (this._blobUrl) {
          URL.revokeObjectURL(this._blobUrl);
          this._blobUrl = null;
        }
      };
      this.isWorkerReady = true;
    } catch (e) {
      console.warn("No fue posible instanciar el Blob Worker. Utilizando cálculo síncrono:", e);
      this.isWorkerReady = false;
    }
  }

  _handleMessage(e) {
    const data = e.data || {};
    const { id, success, error, simResult, interferenceReport } = data;
    const entry = this._callbacks.get(id);
    if (entry) {
      this._callbacks.delete(id);
    }
    const cb = typeof entry === "function" ? entry : entry?.cb;
    const action = entry?.action;
    if (action && id !== this._activeByAction[action]) {
      // Descartar peticiones obsoletas del mismo canal canceladas por cambios rápidos de usuario
      return;
    }
    if (!action && id !== this.activeRequestId) {
      return;
    }
    if (cb) {
      if (success) {
        cb(null, { simResult, interferenceReport });
      } else {
        cb(new Error(error || "Error en el cálculo cinemático del Worker"));
      }
    }
  }

  recomputeAll(payload, callback) {
    const reqId = ++this.activeRequestId;
    this._activeByAction.RECOMPUTE_ALL = reqId;
    if (this.isWorkerReady && this.worker) {
      this._callbacks.set(reqId, { cb: callback, action: "RECOMPUTE_ALL" });
      this.worker.postMessage({
        id: reqId,
        action: "RECOMPUTE_ALL",
        payload
      });
    } else {
      // Repliegue síncrono inmediato en el hilo principal
      try {
        const { vehicle, maneuver, options, obstacles, safetyMarginM } = payload;
        const simResult = buildCompleteSimulationResult(vehicle, maneuver, options);
        const interferenceReport = evaluateObstacleInterferences(simResult, obstacles, {
          safetyMargin: safetyMarginM,
          enableCCD: !options?.previewMode
        });
        callback(null, { simResult, interferenceReport });
      } catch (err) {
        callback(err);
      }
    }
  }

  recomputeInterferences(payload, callback) {
    const reqId = ++this.activeRequestId;
    this._activeByAction.RECOMPUTE_INTERFERENCES = reqId;
    if (this.isWorkerReady && this.worker) {
      this._callbacks.set(reqId, { cb: callback, action: "RECOMPUTE_INTERFERENCES" });
      this.worker.postMessage({
        id: reqId,
        action: "RECOMPUTE_INTERFERENCES",
        payload
      });
    } else {
      try {
        const { simResult, obstacles, safetyMarginM } = payload;
        const interferenceReport = evaluateObstacleInterferences(simResult, obstacles, safetyMarginM);
        callback(null, { interferenceReport });
      } catch (err) {
        callback(err);
      }
    }
  }

  terminate() {
    if (this.worker) {
      this.worker.terminate();
      this.worker = null;
      this.isWorkerReady = false;
    }
    if (this._blobUrl && typeof URL !== "undefined") {
      URL.revokeObjectURL(this._blobUrl);
      this._blobUrl = null;
    }
    this._callbacks.clear();
  }
}
