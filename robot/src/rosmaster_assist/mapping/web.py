"""FastAPI routes for the ROSMASTER mapping UI and API."""

from __future__ import annotations

import asyncio
import logging
import os
import queue
import subprocess
from pathlib import Path
from typing import Any

from fastapi import APIRouter, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, Response
from pydantic import BaseModel, Field
from starlette.background import BackgroundTask
from starlette.concurrency import run_in_threadpool

from .. import config
from .labels import NO_MAP
from .manager import MappingManager

log = logging.getLogger(__name__)
_TEMPLATE = Path(__file__).resolve().parents[1] / "templates" / "map.html"


class SaveMapRequest(BaseModel):
    """Optional map name sent by the browser when saving a map."""

    name: str | None = Field(default=None, max_length=64)


class PointRequest(BaseModel):
    """A point on the map (m, map frame), heading optional (degrees)."""

    x: float
    y: float
    # Alias: the JSON field stays "winkel" (API contract), whatever the code calls it.
    angle: float | None = Field(default=None, alias="winkel")


class LoadRequest(BaseModel):
    name: str = Field(max_length=64)


class LiveRequest(BaseModel):
    aktiv: bool


class PhotoAutoRequest(BaseModel):
    # on/off body, used by /api/mapping/raum3d/aufnahme
    aktiv: bool


class ReturnRequest(BaseModel):
    ziel: str = Field(default="mission", pattern="^(mission|home)$")


class LabelRequest(BaseModel):
    """A room or corridor on the map (m, map frame): ``punkte`` as polygon corners
    (new 10.12.), or as before a rectangle from two opposite corners."""

    name: str = Field(max_length=200)
    art: str = "raum"
    punkte: list[list[float]] | None = None
    x0: float | None = None
    y0: float | None = None
    x1: float | None = None
    y1: float | None = None


class PanoramaRequest(BaseModel):
    # camera name from CAMERA_ROLES; missing = the last one used
    kamera: str | None = None
    # tilt (deg, + = up) for the camera on the servo; missing = the last one
    neigung: float | None = Field(default=None, ge=-90.0, le=90.0)


class ScanRequest(BaseModel):
    # share of the walls (%) to see in 3d, and the time limit (min)
    # missing = COVERAGE_DEFAULT_PCT, COVERAGE_MAX_MIN
    ziel_prozent: float | None = Field(default=None, ge=1.0, le=100.0)
    max_minuten: float | None = Field(default=None, ge=1.0, le=600.0)
    # also a raw recording for the pc mesh (scripts/build_mesh.py), stopped at the end
    roh: bool = False


def create_mapping_router(manager: MappingManager | None = None, drive=None) -> APIRouter:
    """Create the mapping routes.

    The manager is intentionally created here (not started here). Opening
    /map therefore does not start SLAM; only POST /api/mapping/start does.

    ``drive`` is the server's ``MapControl`` (api/map_control.py): start/stop
    the mapping drive, load a map, drive to a point, set the pose. Only the
    server knows the watchdog, homing and interaction, which have to give way
    for this. Without it (tests) there is only mapping and the map.
    """
    mapping_manager = manager or MappingManager()
    router = APIRouter()

    def _control():
        if drive is None:
            raise HTTPException(status_code=503, detail="Kartensteuerung ist nicht eingerichtet.")
        return drive

    def _status() -> dict[str, Any]:
        status = mapping_manager.status()
        status["fahrt"] = drive.state() if drive is not None else None
        return status

    @router.get("/map", include_in_schema=False)
    async def map_page() -> FileResponse:
        if not _TEMPLATE.is_file():
            raise HTTPException(status_code=500, detail="templates/map.html fehlt.")
        return FileResponse(_TEMPLATE, media_type="text/html; charset=utf-8")

    @router.get("/api/mapping/status")
    async def mapping_status() -> dict[str, Any]:
        try:
            return await run_in_threadpool(_status)
        except Exception as exc:  # report Docker/ROS problems as an API response
            log.exception("Could not read mapping status")
            raise HTTPException(status_code=503, detail=str(exc)) from exc

    @router.post("/api/mapping/start")
    async def mapping_start() -> dict[str, Any]:
        # the main map is saved and remembered before slam takes the lidar
        if drive is not None:
            await run_in_threadpool(drive.before_slam)
        try:
            return await run_in_threadpool(mapping_manager.start)
        except (RuntimeError, OSError, subprocess.SubprocessError) as exc:
            log.exception("Could not start mapping")
            raise HTTPException(status_code=503, detail=str(exc)) from exc
        except Exception as exc:
            log.exception("Unexpected error while starting mapping")
            raise HTTPException(status_code=500, detail=str(exc)) from exc

    @router.post("/api/mapping/stop")
    async def mapping_stop() -> dict[str, Any]:
        # Stop first: without SLAM and scan odometry it drives blind.
        if drive is not None:
            drive.stop("Mapping gestoppt")
        try:
            return await run_in_threadpool(mapping_manager.stop)
        except (RuntimeError, OSError, subprocess.SubprocessError) as exc:
            log.exception("Could not stop mapping")
            raise HTTPException(status_code=503, detail=str(exc)) from exc

    @router.post("/api/mapping/fahrt/start")
    async def drive_start() -> dict[str, Any]:
        if drive is None:
            raise HTTPException(status_code=503, detail="Kartierfahrt ist nicht eingerichtet.")
        error = drive.start()
        if error:
            raise HTTPException(status_code=409, detail=error)
        return drive.state()

    @router.post("/api/mapping/fahrt/stop")
    async def drive_stop() -> dict[str, Any]:
        if drive is None:
            raise HTTPException(status_code=503, detail="Kartierfahrt ist nicht eingerichtet.")
        drive.stop("vom Nutzer beendet")
        return drive.state()

    @router.get("/api/mapping/map")
    async def mapping_map() -> dict[str, Any]:
        payload = await run_in_threadpool(mapping_manager.get_map)
        if payload is None:
            raise HTTPException(status_code=404, detail="Noch keine Karte verfügbar.")
        return payload

    @router.post("/api/mapping/save")
    async def mapping_save(request: SaveMapRequest) -> dict[str, Any]:
        try:
            return await run_in_threadpool(mapping_manager.save_map, request.name)
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc
        except OSError as exc:
            log.exception("Could not save map")
            raise HTTPException(status_code=500, detail=str(exc)) from exc

    @router.get("/api/mapping/maps")
    async def mapping_maps() -> list[dict[str, Any]]:
        return await run_in_threadpool(mapping_manager.list_maps)

    # --- Using the map ------------------------------------------------------------

    @router.post("/api/mapping/laden")
    async def mapping_load(request: LoadRequest) -> dict[str, Any]:
        try:
            return await run_in_threadpool(_control().load, request.name)
        except ValueError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc
        except OSError as exc:
            log.exception("Could not load map")
            raise HTTPException(status_code=500, detail=str(exc)) from exc

    @router.get("/api/mapping/ortung")
    async def mapping_localization() -> dict[str, Any]:
        return _control().display()

    @router.post("/api/mapping/ziel")
    async def mapping_goal(request: PointRequest) -> dict[str, Any]:
        control = _control()
        error = control.target(request.x, request.y, request.angle)
        if error:
            raise HTTPException(status_code=409, detail=error)
        return control.display()

    @router.post("/api/mapping/person")
    async def mapping_person(request: PointRequest) -> dict[str, Any]:
        control = _control()
        error = control.check_person(request.x, request.y)
        if error:
            raise HTTPException(status_code=409, detail=error)
        return control.display()

    @router.post("/api/mapping/ziel/stop")
    async def mapping_goal_stop() -> dict[str, Any]:
        control = _control()
        control.goal_stop()
        return control.display()

    @router.post("/api/mapping/pose")
    async def mapping_pose(request: PointRequest) -> dict[str, Any]:
        control = _control()
        error = control.set_pose(request.x, request.y, request.angle)
        if error:
            raise HTTPException(status_code=409, detail=error)
        return control.display()

    # --- Always-on mapping and the way back (E14) ----------------------------------

    @router.get("/api/mapping/live")
    async def mapping_live() -> dict[str, Any]:
        return _control().live_status()

    @router.post("/api/mapping/live")
    async def mapping_live_switch(request: LiveRequest) -> dict[str, Any]:
        control = _control()
        error = control.map_live(request.aktiv)
        if error:
            raise HTTPException(status_code=409, detail=error)
        return control.live_status()

    @router.post("/api/mapping/mission/start")
    async def mapping_mission_start() -> dict[str, Any]:
        control = _control()
        error = control.mission_start()
        if error:
            raise HTTPException(status_code=409, detail=error)
        return control.display()

    @router.post("/api/mapping/zurueck")
    async def mapping_return(request: ReturnRequest) -> dict[str, Any]:
        control = _control()
        error = control.return_to(request.ziel)
        if error:
            raise HTTPException(status_code=409, detail=error)
        return control.display()

    @router.post("/api/mapping/hauptkarte/uebernehmen")
    async def mapping_adopt_slam() -> dict[str, Any]:
        control = _control()
        error = await run_in_threadpool(control.adopt_slam)
        if error:
            raise HTTPException(status_code=409, detail=error)
        return control.display()

    @router.post("/api/mapping/hauptkarte/verwerfen")
    async def mapping_discard_slam() -> dict[str, Any]:
        control = _control()
        error = await run_in_threadpool(control.discard_slam)
        if error:
            raise HTTPException(status_code=409, detail=error)
        return control.display()

    @router.post("/api/mapping/hauptkarte/neu")
    async def mapping_new_main() -> dict[str, Any]:
        control = _control()
        error = await run_in_threadpool(control.new_map)
        if error:
            raise HTTPException(status_code=409, detail=error)
        return control.display()

    # --- Photos on the map -----------------------------------------------------------

    def _photos():
        photos = getattr(_control(), "photos", None)
        if photos is None:
            raise HTTPException(status_code=503, detail="Kartenfotos sind nicht eingerichtet.")
        return photos

    @router.get("/api/mapping/fotos")
    async def photos_list() -> dict[str, Any]:
        return await run_in_threadpool(_photos().listing)

    @router.post("/api/mapping/fotos")
    async def photos_take() -> dict[str, Any]:
        result = _photos().take()
        if isinstance(result, str):
            raise HTTPException(status_code=409, detail=result)
        return result

    @router.delete("/api/mapping/fotos/{photo_id}")
    async def photos_delete(photo_id: str) -> dict[str, Any]:
        if not _photos().delete(photo_id):
            raise HTTPException(status_code=404, detail="Foto nicht gefunden.")
        return {"geloescht": photo_id}

    # --- Room and corridor labels ---------------------------------------------------

    def _labels():
        labels = getattr(_control(), "labels", None)
        if labels is None:
            raise HTTPException(status_code=503, detail="Beschriftungen sind nicht eingerichtet.")
        return labels

    @router.get("/api/mapping/beschriftungen")
    async def labels_list() -> dict[str, Any]:
        return await run_in_threadpool(_labels().listing)

    @router.post("/api/mapping/beschriftungen")
    async def labels_add(request: LabelRequest) -> dict[str, Any]:
        result = await run_in_threadpool(_labels().add, request.name, request.art,
                                         request.x0, request.y0, request.x1, request.y1,
                                         request.punkte)
        if isinstance(result, str):
            raise HTTPException(status_code=409 if result == NO_MAP else 400, detail=result)
        return result

    @router.delete("/api/mapping/beschriftungen/{label_id}")
    async def labels_delete(label_id: str) -> dict[str, Any]:
        if not await run_in_threadpool(_labels().delete, label_id):
            raise HTTPException(status_code=404, detail="Beschriftung nicht gefunden.")
        return {"geloescht": label_id}

    @router.post("/api/mapping/panorama")
    async def panorama_start(request: PanoramaRequest | None = None) -> dict[str, Any]:
        control = _control()
        error = control.start_panorama(
            request.kamera if request is not None else None,
            request.neigung if request is not None else None,
        )
        if error:
            raise HTTPException(status_code=409, detail=error)
        return control.display()

    @router.post("/api/mapping/panorama/stop")
    async def panorama_stop() -> dict[str, Any]:
        control = _control()
        control.cancel_panorama("vom Nutzer abgebrochen")
        return control.display()

    # --- 3d map (mapping/room3d.py) ---

    def _room3d():
        room = getattr(_control(), "room3d", None)
        if room is None:
            raise HTTPException(status_code=503, detail="3D-Karte ist nicht eingerichtet.")
        return room

    @router.get("/api/mapping/raum3d")
    async def room3d_status() -> dict[str, Any]:
        return _room3d().brief()

    @router.get("/api/mapping/raum3d/bloecke", include_in_schema=False)
    async def room3d_blocks() -> Response:
        # binary: int16 triplets (ix, iy, iz), json would be ten times larger
        data = await run_in_threadpool(_room3d().blocks)
        return Response(data, media_type="application/octet-stream",
                        headers={"Cache-Control": "no-store"})

    @router.post("/api/mapping/raum3d/aufnahme")
    async def room3d_recording(request: PhotoAutoRequest) -> dict[str, Any]:
        room = _room3d()
        if request.aktiv and not room.available:
            raise HTTPException(status_code=409, detail="Keine Tiefenkamera -- 3D-Aufnahme geht nicht.")
        room.set_recording(request.aktiv)
        return room.brief()

    @router.post("/api/mapping/raum3d/roh")
    async def room3d_raw(request: PhotoAutoRequest) -> dict[str, Any]:
        room = _room3d()
        if request.aktiv:
            error = room.start_raw()
            if error:
                raise HTTPException(status_code=409, detail=error)
        else:
            room.stop_raw()
        return room.brief()

    @router.get("/api/mapping/raum3d/roh")
    async def room3d_raw_list() -> dict[str, Any]:
        return await run_in_threadpool(_room3d().raw_sessions)

    @router.get("/api/mapping/raum3d/roh/{session}.zip", include_in_schema=False)
    async def room3d_raw_zip(session: str) -> FileResponse:
        room = _room3d()
        if room.raw_running(session):
            raise HTTPException(status_code=409, detail="Rohaufnahme läuft noch -- erst stoppen.")
        try:
            path = await run_in_threadpool(room.raw_zip, session)
        except OSError as exc:
            raise HTTPException(status_code=500, detail=f"ZIP ging nicht: {exc}") from exc
        if path is None:
            raise HTTPException(status_code=404, detail="Rohaufnahme nicht gefunden.")
        return FileResponse(path, media_type="application/zip", filename=f"rohaufnahme_{session}.zip",
                            background=BackgroundTask(os.unlink, path))

    @router.delete("/api/mapping/raum3d/roh/{session}")
    async def room3d_raw_delete(session: str) -> dict[str, Any]:
        if not await run_in_threadpool(_room3d().delete_raw, session):
            raise HTTPException(status_code=404, detail="Rohaufnahme nicht gefunden.")
        return {"geloescht": session}

    @router.post("/api/mapping/raum3d/scan")
    async def room3d_scan_start(request: ScanRequest) -> dict[str, Any]:
        control = _control()
        goal = config.COVERAGE_DEFAULT_PCT if request.ziel_prozent is None else request.ziel_prozent
        error = control.start_scan(goal, request.max_minuten, request.roh)
        if error:
            raise HTTPException(status_code=409, detail=error)
        return control.display()

    @router.post("/api/mapping/raum3d/scan/stop")
    async def room3d_scan_stop() -> dict[str, Any]:
        control = _control()
        control.cancel_scan("vom Nutzer abgebrochen")
        return control.display()

    @router.get("/api/mapping/raum3d/abdeckung")
    async def room3d_coverage() -> dict[str, Any]:
        scan = getattr(_control(), "scan", None)
        if scan is None:
            raise HTTPException(status_code=503, detail="3D-Scan ist nicht eingerichtet.")
        return await run_in_threadpool(scan.coverage)

    @router.delete("/api/mapping/raum3d")
    async def room3d_clear() -> dict[str, Any]:
        room = _room3d()
        await run_in_threadpool(room.clear)
        return room.brief()

    @router.get("/api/mapping/fotos/{name}/{filename}", include_in_schema=False)
    async def photos_file(name: str, filename: str) -> FileResponse:
        path = _photos().file(name, filename)
        if path is None:
            raise HTTPException(status_code=404, detail="Foto nicht gefunden.")
        return FileResponse(path, media_type="image/jpeg")

    @router.websocket("/api/mapping/raum3d/live")
    async def room3d_live(websocket: WebSocket) -> None:
        """Live images for building the mesh on a pc (scripts/build_mesh.py --live):
        text json {"type": "meta"|"status", ...}, binary = one image (room3d.encode_live)"""
        from .room3d import encode_live

        room = getattr(drive, "room3d", None) if drive is not None else None
        await websocket.accept()
        if room is None or not room.available:
            await websocket.send_json({"type": "fehler", "text": "Keine Tiefenkamera oder 3D-Karte aus"})
            await websocket.close()
            return
        q = room.add_live()
        sent_meta = None
        index = 0
        last_status = 0.0
        gone = asyncio.Event()

        async def watch() -> None:
            # the client sends nothing; receive() only returns when it leaves
            try:
                while True:
                    message = await websocket.receive()
                    if message.get("type") == "websocket.disconnect":
                        break
            except Exception:
                pass
            gone.set()

        watcher = asyncio.create_task(watch())
        try:
            while not gone.is_set():
                try:
                    item = await asyncio.to_thread(q.get, True, config.MAP3D_LIVE_WAIT_S)
                except queue.Empty:
                    item = None  # nothing new: a status line now and then
                if gone.is_set():
                    break
                loop_time = asyncio.get_running_loop().time()
                if item is None:
                    if loop_time - last_status >= config.MAP3D_LIVE_STATUS_S:
                        last_status = loop_time
                        brief = room.brief()
                        await websocket.send_json({"type": "status", "text": brief["text"],
                                                   "karte": brief["karte"]})
                    continue
                if item["meta"] is not sent_meta:
                    sent_meta = item["meta"]
                    await websocket.send_json({"type": "meta", **sent_meta})
                data = await asyncio.to_thread(encode_live, item, index)
                index += 1
                await websocket.send_bytes(data)
        except (WebSocketDisconnect, RuntimeError):
            pass
        except Exception:
            log.warning("3D live stream ended with an error", exc_info=True)
        finally:
            watcher.cancel()
            room.remove_live(q)

    @router.websocket("/api/mapping/ws")
    async def mapping_websocket(websocket: WebSocket) -> None:
        """Push the latest map to the browser when a new map arrives."""
        await websocket.accept()
        last_map_received_at: float | None = None
        last_status_at = 0.0
        last_drive: dict[str, Any] | None = None
        last_localization: dict[str, Any] | None = None
        # The page counts as a watcher: if all of them close (and no app is
        # open), a mapping drive or goal drive stops after a deadline.
        if drive is not None:
            drive.page_opened()
        try:
            while True:
                now = asyncio.get_running_loop().time()

                # Status includes Docker inspection; query it less often than
                # the map so the Pi is not needlessly polling Docker.
                if now - last_status_at >= 3.0:
                    try:
                        status = await run_in_threadpool(_status)
                        await websocket.send_json({"type": "status", "data": status})
                    except Exception as exc:
                        await websocket.send_json(
                            {"type": "error", "message": f"Statusfehler: {exc}"}
                        )
                    last_status_at = now

                # Report the mapping drive more often: it does not query Docker,
                # and whoever is watching wants to know what the robot is doing.
                if drive is not None:
                    state = drive.state()
                    if state != last_drive:
                        await websocket.send_json({"type": "fahrt", "data": state})
                        last_drive = state
                    # Where it is on the map, where it is heading.
                    localization = drive.display()
                    if localization != last_localization:
                        await websocket.send_json({"type": "ortung", "data": localization})
                        last_localization = localization

                payload = await run_in_threadpool(mapping_manager.get_map)
                if payload is not None:
                    received_at = payload.get("received_at")
                    if received_at != last_map_received_at:
                        await websocket.send_json({"type": "map", "data": payload})
                        last_map_received_at = received_at

                await asyncio.sleep(0.5)
        except WebSocketDisconnect:
            return
        except Exception:
            log.exception("Mapping WebSocket closed unexpectedly")
            try:
                await websocket.close(code=1011)
            except Exception:
                pass
        finally:
            if drive is not None:
                drive.page_closed()

    # Expose the instance for optional application shutdown handling.
    router.mapping_manager = mapping_manager  # type: ignore[attr-defined]
    return router
