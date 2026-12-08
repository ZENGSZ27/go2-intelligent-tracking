"""FastAPI + WebSocket + MJPEG dashboard server and ROS 2 entrypoint."""

from __future__ import annotations

import argparse
import asyncio
from contextlib import asynccontextmanager
from pathlib import Path
import sys
from typing import Any, Dict, List, Optional, Set

from fastapi import FastAPI, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles

from .metrics import TelemetryStore
from .mock_sim import MockTelemetryDriver
from .models import (
    BEHAVIOR_STATE_NAMES,
    HealthResponse,
    SafetyEstopRequest,
    ServiceActionResponse,
    TargetLockRequest,
    TrackingModeRequest,
)
from .ros_bridge import ROS2_AVAILABLE, RosBridgeRunner


def resolve_static_dir() -> Optional[Path]:
    """Locate built static React frontend bundle inside package or ROS share directory."""
    local_static = Path(__file__).resolve().parent / 'static'
    if (local_static / 'index.html').is_file():
        return local_static
    try:
        from ament_index_python.packages import get_package_share_directory

        share_static = Path(get_package_share_directory('go2_dashboard')) / 'static'
        if (share_static / 'index.html').is_file():
            return share_static
    except Exception:
        pass
    return local_static if local_static.is_dir() else None


class DashboardServiceContext:
    """Binds TelemetryStore to either real ROS 2 DashboardBridgeNode or standalone mock driver."""

    def __init__(
        self,
        *,
        mock_mode: bool = False,
        runtime_mode: str = 'auto',
        default_host: str = '0.0.0.0',
        default_port: int = 8080,
        ws_hz: float = 10.0,
        video_fps_limit: float = 20.0,
        service_timeout_sec: float = 2.0,
        ros_args: Optional[List[str]] = None,
        manage_lifecycle: bool = True,
    ):
        self.mock_mode = bool(mock_mode)
        self.default_host = str(default_host)
        self.default_port = int(default_port)
        self.ws_hz = max(1.0, min(30.0, float(ws_hz)))
        self.video_fps_limit = max(1.0, min(30.0, float(video_fps_limit)))
        self.service_timeout_sec = max(0.2, float(service_timeout_sec))
        self.ros_args = ros_args
        self.manage_lifecycle = manage_lifecycle

        self.store = TelemetryStore(mock_mode=self.mock_mode, runtime_mode=runtime_mode)
        self.mock_driver: Optional[MockTelemetryDriver] = MockTelemetryDriver(self.store) if self.mock_mode else None
        self.ros_runner: Optional[RosBridgeRunner] = None
        self.ws_clients: Set[WebSocket] = set()
        self._started = False

    def start(self) -> None:
        if self._started:
            return
        self._started = True
        if self.mock_driver is not None:
            self.mock_driver.start()
        elif self.manage_lifecycle:
            self.ros_runner = RosBridgeRunner(
                self.store,
                ros_args=self.ros_args,
                default_host=self.default_host,
                default_port=self.default_port,
            )
            if self.ros_runner is not None:
                try:
                    self.ws_hz = max(1.0, min(30.0, float(self.ros_runner.node.get_parameter('telemetry_ws_hz').value)))
                    self.video_fps_limit = max(1.0, min(30.0, float(self.ros_runner.node.get_parameter('video_fps_limit').value)))
                    self.service_timeout_sec = max(0.2, float(self.ros_runner.node.get_parameter('service_timeout_sec').value))
                except Exception:
                    pass

    def stop(self) -> None:
        if not self._started:
            return
        self._started = False
        if self.mock_driver is not None:
            self.mock_driver.stop()
        if self.ros_runner is not None:
            self.ros_runner.shutdown()
            self.ros_runner = None

    def is_sim_time(self) -> bool:
        if self.ros_runner is not None:
            return self.ros_runner.node.is_sim_time()
        return self.store.runtime_mode == 'simulation'

    def snapshot(self) -> Dict[str, Any]:
        return self.store.snapshot(use_sim_time=self.is_sim_time())

    async def set_tracking_mode(self, command: str) -> ServiceActionResponse:
        if self.mock_driver is not None:
            res = self.mock_driver.handle_tracking_mode(command)
            return ServiceActionResponse(
                success=bool(res['success']),
                message=str(res['message']),
                current_state=int(res['current_state']),
                state_name=str(res['state_name']),
                mode='mock',
            )
        if self.ros_runner is None:
            raise HTTPException(status_code=503, detail='ROS 2 bridge is not active')
        try:
            fut = self.ros_runner.node.call_tracking_mode(command)
            resp = await asyncio.wait_for(asyncio.wrap_future(fut), timeout=self.service_timeout_sec)
            state_code = int(resp.current_state)
            state_name = BEHAVIOR_STATE_NAMES.get(state_code, 'UNKNOWN')
            self.store.add_log('info', 'operator', f'Mode command "{command}" -> {state_name}: {resp.message}')
            return ServiceActionResponse(
                success=bool(resp.success),
                message=str(resp.message),
                current_state=state_code,
                state_name=state_name,
                mode='ros2',
            )
        except asyncio.TimeoutError as exc:
            raise HTTPException(status_code=504, detail='Timeout calling /behavior/set_tracking_mode') from exc
        except RuntimeError as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc

    async def set_target_lock(self, req: TargetLockRequest) -> ServiceActionResponse:
        if self.mock_driver is not None:
            res = self.mock_driver.handle_target_lock(
                req.lock, req.target_id, req.target_class, req.norm_x, req.norm_y
            )
            return ServiceActionResponse(
                success=bool(res['success']),
                message=str(res['message']),
                locked_target_id=int(res['locked_target_id']),
                mode='mock',
            )
        if self.ros_runner is None:
            raise HTTPException(status_code=503, detail='ROS 2 bridge is not active')
        try:
            fut = self.ros_runner.node.call_target_lock(
                req.lock, req.target_id, req.target_class, req.norm_x, req.norm_y
            )
            resp = await asyncio.wait_for(asyncio.wrap_future(fut), timeout=self.service_timeout_sec)
            self.store.add_log(
                'info',
                'operator',
                f"Target {'lock' if req.lock else 'unlock'} -> ID #{resp.locked_target_id}: {resp.message}",
            )
            return ServiceActionResponse(
                success=bool(resp.success),
                message=str(resp.message),
                locked_target_id=int(resp.locked_target_id),
                mode='ros2',
            )
        except asyncio.TimeoutError as exc:
            raise HTTPException(status_code=504, detail='Timeout calling /behavior/set_target_lock') from exc
        except RuntimeError as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc

    async def set_safety_estop(self, req: SafetyEstopRequest) -> ServiceActionResponse:
        if self.mock_driver is not None:
            res = self.mock_driver.handle_estop(req.engage, req.reason)
            return ServiceActionResponse(
                success=bool(res['success']),
                message=str(res['message']),
                estop_active=bool(res['estop_active']),
                mode='mock',
            )
        if self.ros_runner is None:
            raise HTTPException(status_code=503, detail='ROS 2 bridge is not active')
        try:
            fut = self.ros_runner.node.call_safety_estop(req.engage, req.reason)
            resp = await asyncio.wait_for(asyncio.wrap_future(fut), timeout=self.service_timeout_sec)
            level = 'critical' if req.engage else 'info'
            self.store.add_log(
                level,
                'operator',
                f"Auxiliary E-stop {'ENGAGED' if req.engage else 'RELEASED'}: {resp.message}",
            )
            return ServiceActionResponse(
                success=bool(resp.success),
                message=str(resp.message),
                estop_active=bool(req.engage) if resp.success else None,
                mode='ros2',
            )
        except asyncio.TimeoutError as exc:
            raise HTTPException(status_code=504, detail='Timeout calling /safety/estop') from exc
        except RuntimeError as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc


def create_app(
    *,
    mock_mode: bool = False,
    runtime_mode: str = 'auto',
    ws_hz: float = 10.0,
    video_fps_limit: float = 20.0,
    service_timeout_sec: float = 2.0,
    ros_args: Optional[List[str]] = None,
    manage_lifecycle: bool = True,
    context: Optional[DashboardServiceContext] = None,
    static_dir: Optional[Path] = None,
) -> FastAPI:
    """Create configured FastAPI application for the Go2 Intelligent Tracking Dashboard."""
    ctx = context or DashboardServiceContext(
        mock_mode=mock_mode,
        runtime_mode=runtime_mode,
        ws_hz=ws_hz,
        video_fps_limit=video_fps_limit,
        service_timeout_sec=service_timeout_sec,
        ros_args=ros_args,
        manage_lifecycle=manage_lifecycle,
    )

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        ctx.start()
        try:
            yield
        finally:
            ctx.stop()

    app = FastAPI(
        title='Go2 Intelligent Tracking Console API',
        version='0.1.0',
        lifespan=lifespan,
    )
    app.state.dashboard_ctx = ctx

    @app.get('/api/health', response_model=HealthResponse)
    async def get_health() -> HealthResponse:
        snap = ctx.snapshot()
        return HealthResponse(
            status='ok',
            mode=snap['mode'],
            system_mode=snap['system_mode'],
            connected=True,
            ros_connected=bool(snap['ros_connected']),
            mock_mode=ctx.mock_mode,
            uptime_sec=ctx.store.uptime_sec(),
            ws_clients=len(ctx.ws_clients),
        )

    @app.get('/api/state')
    async def get_state() -> JSONResponse:
        return JSONResponse(content=ctx.snapshot())

    @app.post('/api/tracking/mode', response_model=ServiceActionResponse)
    async def post_tracking_mode(body: TrackingModeRequest) -> ServiceActionResponse:
        return await ctx.set_tracking_mode(body.command)

    @app.post('/api/tracking/lock', response_model=ServiceActionResponse)
    async def post_target_lock(body: TargetLockRequest) -> ServiceActionResponse:
        return await ctx.set_target_lock(body)

    @app.post('/api/safety/estop', response_model=ServiceActionResponse)
    async def post_safety_estop(body: SafetyEstopRequest) -> ServiceActionResponse:
        return await ctx.set_safety_estop(body)

    @app.get('/api/video/snapshot.jpg')
    async def get_video_snapshot(
        source: str = Query('auto', pattern='^(auto|raw|debug)$'),
        overlay: Optional[bool] = Query(None),
    ) -> Response:
        jpeg_bytes, _ = ctx.store.get_frame_jpeg(source=source, overlay=overlay)
        return Response(
            content=jpeg_bytes,
            media_type='image/jpeg',
            headers={'Cache-Control': 'no-store, no-cache, must-revalidate'},
        )

    @app.get('/api/video/mjpeg')
    async def get_video_mjpeg(
        request: Request,
        source: str = Query('auto', pattern='^(auto|raw|debug)$'),
        overlay: Optional[bool] = Query(None),
        max_frames: Optional[int] = Query(None, ge=1),
    ) -> StreamingResponse:
        min_period = 1.0 / ctx.video_fps_limit

        async def _mjpeg_generator():
            last_seq = -1
            last_sent = 0.0
            sent_frames = 0
            while True:
                if await request.is_disconnected():
                    break
                loop = asyncio.get_running_loop()
                now = loop.time()
                jpeg_bytes, seq = ctx.store.get_frame_jpeg(source=source, overlay=overlay)
                # Send whenever a new frame arrives, or at 2 Hz keepalive if camera hasn't started yet
                if seq != last_seq or (now - last_sent) >= 0.5:
                    last_seq = seq
                    last_sent = now
                    header = (
                        b'--frame\r\n'
                        b'Content-Type: image/jpeg\r\n'
                        + f'Content-Length: {len(jpeg_bytes)}\r\n\r\n'.encode('ascii')
                    )
                    yield header + jpeg_bytes + b'\r\n'
                    sent_frames += 1
                    if max_frames is not None and sent_frames >= max_frames:
                        break
                await asyncio.sleep(min_period)

        return StreamingResponse(
            _mjpeg_generator(),
            media_type='multipart/x-mixed-replace; boundary=frame',
            headers={'Cache-Control': 'no-store, no-cache, must-revalidate'},
        )

    @app.websocket('/ws/telemetry')
    async def ws_telemetry(websocket: WebSocket) -> None:
        await websocket.accept()
        ctx.ws_clients.add(websocket)
        period = 1.0 / ctx.ws_hz
        try:
            while True:
                await websocket.send_json(ctx.snapshot())
                await asyncio.sleep(period)
        except WebSocketDisconnect:
            pass
        except Exception:
            pass
        finally:
            ctx.ws_clients.discard(websocket)

    @app.websocket('/ws/video')
    async def ws_video(
        websocket: WebSocket,
        source: str = 'auto',
        overlay: Optional[bool] = None,
    ) -> None:
        await websocket.accept()
        min_period = 1.0 / ctx.video_fps_limit
        last_seq = -1
        last_sent = 0.0
        try:
            while True:
                loop = asyncio.get_running_loop()
                now = loop.time()
                jpeg_bytes, seq = ctx.store.get_frame_jpeg(source=source, overlay=overlay)
                if seq != last_seq or (now - last_sent) >= 0.5:
                    last_seq = seq
                    last_sent = now
                    await websocket.send_bytes(jpeg_bytes)
                await asyncio.sleep(min_period)
        except WebSocketDisconnect:
            pass
        except Exception:
            pass

    resolved_static = static_dir or resolve_static_dir()
    if resolved_static is not None and resolved_static.is_dir():
        assets_dir = resolved_static / 'assets'
        if assets_dir.is_dir():
            app.mount('/assets', StaticFiles(directory=str(assets_dir)), name='assets')

        @app.get('/', include_in_schema=False)
        async def serve_spa_index() -> Response:
            index_file = resolved_static / 'index.html'
            if index_file.is_file():
                return FileResponse(str(index_file))
            return JSONResponse(
                {'message': 'Frontend static bundle not built yet. Run npm run build in frontend/.'},
                status_code=200,
            )

        @app.get('/{full_path:path}', include_in_schema=False)
        async def serve_spa_fallback(full_path: str) -> Response:
            if full_path.startswith('api/') or full_path.startswith('ws/'):
                raise HTTPException(status_code=404, detail='Not Found')
            candidate = (resolved_static / full_path).resolve()
            try:
                candidate.relative_to(resolved_static.resolve())
            except ValueError as exc:
                raise HTTPException(status_code=403, detail='Forbidden') from exc
            if candidate.is_file():
                return FileResponse(str(candidate))
            index_file = resolved_static / 'index.html'
            if index_file.is_file():
                return FileResponse(str(index_file))
            raise HTTPException(status_code=404, detail='Frontend bundle not found')

    return app


def _parse_cli_args(argv: Optional[List[str]] = None) -> tuple[argparse.Namespace, List[str]]:
    raw_args = list(sys.argv[1:] if argv is None else argv)
    clean_args = raw_args
    if ROS2_AVAILABLE:
        try:
            from rclpy.utilities import remove_ros_args

            clean_args = remove_ros_args(['dashboard_bridge_node', *raw_args])[1:]
        except Exception:
            pass

    parser = argparse.ArgumentParser(description='Go2 Intelligent Tracking Web Dashboard Server')
    parser.add_argument('--host', default='0.0.0.0', help='HTTP bind address (default: 0.0.0.0)')
    parser.add_argument('--port', type=int, default=8080, help='HTTP port (default: 8080)')
    parser.add_argument(
        '--runtime-mode',
        default='auto',
        choices=['auto', 'simulation', 'real', 'mock'],
        help='Display runtime badge mode (default: auto)',
    )
    parser.add_argument(
        '--standalone-demo',
        '--mock',
        dest='standalone_demo',
        action='store_true',
        help='Run standalone mock telemetry generator without ROS 2 (for UI testing only)',
    )
    parser.add_argument('--ws-hz', type=float, default=10.0, help='WebSocket telemetry broadcast rate (Hz)')
    parser.add_argument('--log-level', default='info', help='Uvicorn log level')
    ns, _unknown = parser.parse_known_args(clean_args)
    return ns, raw_args


def main(args: Optional[List[str]] = None) -> None:
    """ROS 2 and CLI entrypoint launching the FastAPI/Uvicorn dashboard server."""
    import uvicorn

    ns, raw_args = _parse_cli_args(args)
    mock_mode = bool(ns.standalone_demo or ns.runtime_mode == 'mock')

    # In ROS 2 mode, allow ROS parameters (--params-file / -p host:=... -p port:=...) to override defaults
    host = ns.host
    port = ns.port
    runtime_mode = ns.runtime_mode
    ws_hz = ns.ws_hz

    context: Optional[DashboardServiceContext] = None
    if not mock_mode:
        if not ROS2_AVAILABLE:
            raise RuntimeError(
                'ROS 2 libraries (rclpy / go2_interfaces) are unavailable. '
                'Source ROS 2 Humble + go2_tracking_ws_build/install or pass --standalone-demo.'
            )
        context = DashboardServiceContext(
            mock_mode=False,
            runtime_mode=runtime_mode,
            default_host=host,
            default_port=port,
            ws_hz=ws_hz,
            ros_args=raw_args,
            manage_lifecycle=True,
        )
        # Initialize ROS bridge before uvicorn.run so ROS parameter overrides for host/port take effect
        context.start()
        assert context.ros_runner is not None
        node = context.ros_runner.node
        host = str(node.get_parameter('host').value or host)
        port = int(node.get_parameter('port').value or port)
        mock_param = bool(node.get_parameter('mock_mode').value)
        if mock_param:
            context.stop()
            context = DashboardServiceContext(mock_mode=True, runtime_mode='mock', ws_hz=ws_hz)

    app = create_app(
        mock_mode=mock_mode,
        runtime_mode=runtime_mode,
        ws_hz=ws_hz,
        ros_args=raw_args,
        context=context,
    )
    uvicorn.run(app, host=host, port=port, log_level=ns.log_level, access_log=False)


if __name__ == '__main__':
    main()
