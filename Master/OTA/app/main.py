"""FastAPI application for the independent OTA agent.
独立 OTA 代理的 FastAPI 应用。

The service is intentionally independent from ``iir.target``; the systemd unit
must not be ``PartOf=iir.target``. Production uses real machine state and backends.
本服务有意独立于 ``iir.target``；systemd 单元不得设置 ``PartOf=iir.target``。
生产运行时使用真实设备状态与后端。
"""

from __future__ import annotations

import hashlib
import hmac
import logging
import shutil
import time
import uuid
from collections import deque
from contextlib import asynccontextmanager
from dataclasses import dataclass, replace
from pathlib import Path
from typing import BinaryIO

from fastapi import Depends, FastAPI, File, Header, HTTPException, UploadFile, WebSocket
from fastapi.concurrency import run_in_threadpool

from iir_common.http_auth import verify_admin_bearer
from iir_common.websocket import WebSocketBroadcast

from .runtime import build_backends, build_version_verifier, VersionVerificationError
from .telemetry import GatewayStateReader, TelemetryError
from .interlocks import all_passed, evaluate_interlocks, evaluate_vehicle_interlocks
from .manifest import LoadedPackage, PackageError, load_package, remove_tree
from .models import ApplyRequest, InterlockStatus, OtaStatus, UploadPreview
from .settings import Settings


@dataclass(frozen=True)
class VerifiedUpload:
    """An upload ID bound to the package that passed precheck.
    绑定上传编号与通过预检的升级包。
    """

    package_id: str
    package: LoadedPackage


class OtaState:
    """In-memory state for the single active OTA job.
    单个活跃 OTA 任务的进程内状态。
    """

    def __init__(self):
        self.upload: VerifiedUpload | None = None
        self.busy = False
        self.last_job: dict | None = None
        self.history: deque[dict] = deque(maxlen=20)
        self.progress = 0
        self.stage = 'IDLE'

    def finish_job(self, job: dict) -> None:
        self.last_job = job
        self.history.append(dict(job))
        self.busy = False


def create_app(settings: Settings | None = None, *,
               flasher=None, host_updater=None, model_updater=None,
               interlock_provider=None, version_verifier=None) -> FastAPI:
    """Create the OTA FastAPI application with injectable backends.
    使用可注入后端创建 OTA FastAPI 应用。
    """
    settings = settings or Settings.from_env()
    if not settings.admin_token.strip() and not settings.password_sha256:
        raise ValueError('IIR_ADMIN_TOKEN, IIR_OTA_ADMIN_TOKEN or OPI_WEB_PASSWORD_SHA256 is required')
    settings.package_dir.mkdir(parents=True, exist_ok=True)
    settings.work_dir.mkdir(parents=True, exist_ok=True)
    real_flasher, real_host, real_model = build_backends(settings)
    flasher = flasher if flasher is not None else real_flasher
    host_updater = host_updater if host_updater is not None else real_host
    model_updater = model_updater if model_updater is not None else real_model
    reader = GatewayStateReader(settings)
    provider = interlock_provider if interlock_provider is not None else reader
    verify_version = version_verifier if version_verifier is not None else build_version_verifier(settings, reader)
    state = OtaState()
    manager = WebSocketBroadcast()

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        """Yield the application lifespan; cleanup is best-effort.
        运行应用生命周期；清理工作为尽力而为。
        """
        yield

    app = FastAPI(title='XZCIT-IIR OTA Agent', version='0.1.0', lifespan=lifespan)

    def authorize(authorization: str | None = Header(default=None)):
        """Verify the same admin credentials accepted by Web-Next.
        校验 Web-Next 接受的管理员凭据。
        """
        if authorization and authorization.startswith('Bearer ') and settings.password_sha256:
            password = authorization[len('Bearer '):]
            digest = hashlib.sha256(password.encode()).hexdigest()
            if hmac.compare_digest(digest.encode(), settings.password_sha256.encode()):
                return
        verify_admin_bearer(authorization, settings.admin_token, detail='OTA_ADMIN_AUTH_REQUIRED')

    async def current_inputs():
        try:
            return await run_in_threadpool(provider)
        except TelemetryError as exc:
            raise HTTPException(status_code=503, detail={'code': 'OTA_TELEMETRY_UNAVAILABLE', 'message': str(exc)}) from exc

    @app.get('/api/ota/status', response_model=OtaStatus, dependencies=[Depends(authorize)])
    async def status():
        """Return versions, five interlock states and recent history.
        返回版本、五重互锁状态与最近历史。
        """
        inputs = await current_inputs()
        return OtaStatus(
            versions={
                'firmware': settings.firmware_version,
                'master': settings.master_version,
                'model': settings.model_version,
            },
            interlocks=await run_in_threadpool(evaluate_interlocks, inputs),
            busy=state.busy,
            last_job=state.last_job,
            history=list(state.history),
            stage=state.stage, percent=state.progress,
        )

    @app.post('/api/ota/upload', response_model=UploadPreview, dependencies=[Depends(authorize)])
    async def upload(file: UploadFile = File(...)):
        """Receive an offline .tar.gz package and run the pre-check.
        接收离线 .tar.gz 升级包并执行预检。
        """
        if state.busy:
            raise HTTPException(status_code=409, detail='another OTA job is running')
        if not (file.filename or '').endswith('.tar.gz'):
            raise HTTPException(status_code=400, detail='package must be a .tar.gz')
        package_id = uuid.uuid4().hex[:16]
        archive = settings.package_dir / f'{package_id}.tar.gz'
        work = settings.work_dir / package_id
        state.busy = True
        try:
            loaded = await run_in_threadpool(_store_and_load_package, file.file, archive, work)
            if state.upload is not None:
                remove_tree(state.upload.package.package_dir)
            state.upload = VerifiedUpload(package_id, loaded)
        except PackageError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        finally:
            state.busy = False
        artifacts = {
            name: {'path': str(path), 'version': loaded.manifest.artifacts[name].version}
            for name, path in loaded.artifact_paths.items()
        }
        return UploadPreview(
            package_id=package_id,
            release_version=loaded.manifest.release_version,
            target=loaded.manifest.target.model_dump(),
            artifacts=artifacts,
        )

    @app.post('/api/ota/apply', dependencies=[Depends(authorize)])
    async def apply(request: ApplyRequest):
        """Check the five interlocks and execute the selected update scope.
        校验五重互锁并执行选定的更新范围。
        """
        scope = 'master' if request.scope == 'host' else request.scope
        if scope not in ('all', 'firmware', 'master', 'model'):
            raise HTTPException(status_code=400, detail='invalid scope')
        if state.busy:
            raise HTTPException(status_code=409, detail='another OTA job is running')
        selected = state.upload
        if selected is None or selected.package_id != request.package_id:
            raise HTTPException(status_code=404, detail='package not found; upload first')
        inputs = await current_inputs()
        if state.busy:
            raise HTTPException(status_code=409, detail='another OTA job is running')
        if state.upload is not selected:
            raise HTTPException(status_code=409, detail='package changed during precheck; upload again')
        package = selected.package
        interlocks = evaluate_interlocks(replace(inputs, manifest_target=package.manifest.target.model_dump()))
        if not all_passed(interlocks):
            raise HTTPException(status_code=409, detail={'code': 'OTA_INTERLOCK_BLOCKED', 'interlocks': [item.model_dump() for item in interlocks]})
        job = {'job_id': uuid.uuid4().hex[:12], 'scope': scope, 'status': 'running'}
        previous_progress = state.stage, state.progress
        state.busy = True
        state.stage = 'PRECHECK'
        state.progress = 0
        try:
            await manager.broadcast({'t': 'ota_progress', 'stage': state.stage, 'percent': 0})
        except BaseException:
            # No backend has started, so restore the last settled progress.
            state.stage, state.progress = previous_progress
            state.busy = False
            raise
        try:
            if scope in ('all', 'firmware'):
                firmware = package.artifact_paths.get('firmware')
                if firmware is None:
                    raise HTTPException(status_code=400, detail='firmware artifact missing')
                expected = package.manifest.artifacts['firmware'].version
                if not expected:
                    raise ValueError('firmware artifact target version missing')
                result = await run_in_threadpool(
                    flasher.flash, firmware, version=expected,
                    progress=lambda percent, stage: _record_progress(state, percent, stage))
                job['firmware'] = result.__dict__ if hasattr(result, '__dict__') else str(result)
                if result.success is not True:
                    job['status'] = 'ROLLED_BACK' if result.rolled_back else 'FAILED'
                    raise RuntimeError(f'OTA_FLASH_FAILED: {job["firmware"]}')
                state.stage = 'VERIFY_VERSION'
                try:
                    actual = await run_in_threadpool(verify_version, expected, time.time())
                    if actual != expected:
                        raise VersionVerificationError(f'expected {expected}, got {actual}')
                except Exception as exc:
                    job['status'] = 'FAILED_VERSION_VERIFY'
                    raise VersionVerificationError(f'FAILED_VERSION_VERIFY: {exc}') from exc
                job['firmware']['version'] = actual
            if scope in ('all', 'master'):
                master = package.artifact_paths.get('master_bundle')
                if master is None:
                    raise HTTPException(status_code=400, detail='master_bundle artifact missing')
                entry = package.manifest.artifacts['master_bundle']
                result = await run_in_threadpool(
                    host_updater.apply, master,
                    version=entry.version or package.manifest.release_version,
                    expected_sha256=entry.sha256)
                job['master'] = result
                _require_success(result, job, 'OTA_HOST_UPDATE_FAILED')
            if scope in ('all', 'model'):
                model = package.artifact_paths.get('rknn_model')
                if model is None:
                    raise HTTPException(status_code=400, detail='rknn_model artifact missing')
                entry = package.manifest.artifacts['rknn_model']
                model_kwargs = {
                    'version': entry.version or package.manifest.release_version,
                    'expected_sha256': entry.sha256,
                }
                labels = (package.label_paths or {}).get('rknn_model')
                if labels is not None:
                    model_kwargs['labels_file'] = labels
                result = await run_in_threadpool(
                    model_updater.apply, model, **model_kwargs)
                job['model'] = result
                _require_success(result, job, 'OTA_MODEL_UPDATE_FAILED')
            job['status'] = 'SUCCESS'
            state.stage = 'DONE'
            state.progress = 100
        except Exception as exc:  # noqa: BLE001
            logging.getLogger(__name__).exception('OTA apply failed')
            if job['status'] == 'running':
                job['status'] = 'FAILED'
            job['message'] = str(exc)
            job['code'] = job['status'] if job['status'] == 'FAILED_VERSION_VERIFY' else 'OTA_BACKEND_FAILED'
            state.stage = job['status']
        finally:
            state.finish_job(job)
            await manager.broadcast({'t': 'ota_progress', 'stage': state.stage,
                                     'percent': state.progress, 'job': job})
        if job['status'] != 'SUCCESS':
            raise HTTPException(status_code=500, detail=job)
        return job

    @app.post('/api/ota/rollback', dependencies=[Depends(authorize)])
    async def rollback():
        """Trigger host and model rollback for the previous release.
        触发主机与模型回滚到上一版本。
        """
        if state.busy:
            raise HTTPException(status_code=409, detail='another OTA job is running')
        inputs = await current_inputs()
        if state.busy:
            raise HTTPException(status_code=409, detail='another OTA job is running')
        checks = evaluate_vehicle_interlocks(inputs)
        if not all_passed(checks):
            raise HTTPException(status_code=409, detail='OTA_INTERLOCK_BLOCKED')
        state.busy = True
        job = {'status': 'running'}
        try:
            job['host'] = await run_in_threadpool(host_updater.rollback)
            _require_success(job['host'], job, 'OTA_HOST_ROLLBACK_FAILED')
            job['model'] = await run_in_threadpool(model_updater.rollback)
            _require_success(job['model'], job, 'OTA_MODEL_ROLLBACK_FAILED')
            job['status'] = 'ROLLED_BACK'
        except Exception as exc:
            job.update(status='FAILED', code='OTA_ROLLBACK_FAILED', message=str(exc))
        finally:
            state.stage = job['status']
            state.finish_job(job)
        if job['status'] == 'FAILED':
            raise HTTPException(status_code=500, detail=job)
        await manager.broadcast({'t': 'ota_progress', 'stage': 'ROLLED_BACK', 'percent': 0, 'job': job})
        return job

    @app.websocket('/ws/ota/progress')
    async def progress_socket(websocket: WebSocket):
        """Push status on connect and live job progress afterward.
        连接时推送状态，之后推送实时任务进度。
        """
        try:
            authorize(websocket.headers.get('authorization'))
        except HTTPException:
            await websocket.close(code=4401)
            return

        async def snapshot() -> dict:
            return {'t': 'ota_status', 'stage': state.stage, 'percent': state.progress, 'busy': state.busy}

        await manager.serve(websocket, snapshot)

    return app


def _store_and_load_package(source: BinaryIO, archive: Path, work: Path) -> LoadedPackage:
    with archive.open('wb') as stream:
        shutil.copyfileobj(source, stream)
    return load_package(archive, work)


def _require_success(result: dict, job: dict, code: str) -> None:
    """Reject failed backend results even when no exception was raised.
    即使后端未抛异常，也拒绝失败的结果。
    """
    if result.get('success') is not True or result.get('rolled_back') is True:
        job['status'] = 'ROLLED_BACK' if result.get('rolled_back') is True else 'FAILED'
        raise RuntimeError(f'{code}: {result}')


def _record_progress(state: OtaState, percent: int, stage: str) -> None:
    """Record one progress event without blocking the flasher callback.
    在不阻塞刷写回调的情况下记录一条进度事件。
    """
    state.progress = int(percent)
    state.stage = str(stage)
