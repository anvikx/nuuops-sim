import json
from collections.abc import Callable
from http import HTTPStatus

from pydantic import TypeAdapter, ValidationError

from nuuops_sim.api.control_target import ControlTarget
from nuuops_sim.api.http_request import HttpRequest
from nuuops_sim.api.http_response import HttpResponse
from nuuops_sim.api.run_status import RunStatus
from nuuops_sim.config import FaultBody

LOG_PAGE_MAX_RECORDS = 200
_AFTER_LINE_PARAMETER = "after_line"
_FAULT_BODY_ADAPTER: TypeAdapter[FaultBody] = TypeAdapter(FaultBody)

Handler = Callable[[HttpRequest], HttpResponse]


def error_response(status: int, reason: str) -> HttpResponse:
    return HttpResponse(status, {"error": reason})


class ControlRouter:
    """Maps method and path to a handler. A handler returns a response and never touches the
    network, so the server owns every socket concern.
    """

    def __init__(self, target: ControlTarget) -> None:
        self._target = target
        self._routes: dict[str, dict[str, Handler]] = {
            "/status": {"GET": self._status},
            "/pause": {"POST": self._pause},
            "/resume": {"POST": self._resume},
            "/step": {"POST": self._step},
            "/stop": {"POST": self._stop},
            "/faults": {"POST": self._inject_fault},
            "/log": {"GET": self._log},
        }

    def handle(self, request: HttpRequest) -> HttpResponse:
        handlers = self._routes.get(request.path)
        if handlers is None:
            return error_response(HTTPStatus.NOT_FOUND, "unknown path")
        handler = handlers.get(request.method)
        if handler is None:
            allowed = ", ".join(sorted(handlers))
            return HttpResponse(
                HTTPStatus.METHOD_NOT_ALLOWED,
                {"error": "method not allowed"},
                {"Allow": allowed},
            )
        return handler(request)

    def _status(self, _request: HttpRequest) -> HttpResponse:
        return self._status_response(HTTPStatus.OK)

    def _pause(self, _request: HttpRequest) -> HttpResponse:
        self._target.pause()
        return self._status_response(HTTPStatus.OK)

    def _resume(self, _request: HttpRequest) -> HttpResponse:
        self._target.resume()
        return self._status_response(HTTPStatus.OK)

    def _stop(self, _request: HttpRequest) -> HttpResponse:
        self._target.stop()
        return self._status_response(HTTPStatus.OK)

    def _step(self, _request: HttpRequest) -> HttpResponse:
        if not self._target.status().is_paused:
            return error_response(HTTPStatus.CONFLICT, "step needs a paused run")
        self._target.step_once()
        return self._status_response(HTTPStatus.OK)

    def _inject_fault(self, request: HttpRequest) -> HttpResponse:
        try:
            document = json.loads(request.body)
        except ValueError:
            return error_response(HTTPStatus.BAD_REQUEST, "body is not valid JSON")
        try:
            body = _FAULT_BODY_ADAPTER.validate_python(document)
        except ValidationError as error:
            details = error.errors(include_url=False, include_context=False, include_input=False)
            return HttpResponse(
                HTTPStatus.UNPROCESSABLE_ENTITY,
                {"error": "invalid fault", "details": details},
            )
        self._target.queue_fault(body)
        return HttpResponse(HTTPStatus.ACCEPTED, {"queued": body.type})

    def _log(self, request: HttpRequest) -> HttpResponse:
        values = request.query.get(_AFTER_LINE_PARAMETER, ["0"])
        if len(values) != 1 or not values[0].isdigit():
            return error_response(HTTPStatus.BAD_REQUEST, "after_line must be a whole number")
        page = self._target.read_log(int(values[0]), LOG_PAGE_MAX_RECORDS)
        return HttpResponse(
            HTTPStatus.OK,
            {"records": list(page.records), "next_after_line": page.next_after_line},
        )

    def _status_response(self, status_code: HTTPStatus) -> HttpResponse:
        return HttpResponse(status_code, _status_body(self._target.status()))


def _status_body(status: RunStatus) -> dict[str, object]:
    return {
        "scenario": status.scenario_name,
        "mode": status.run_mode,
        "state": "paused" if status.is_paused else "running",
        "tick_count": status.tick_count,
        "virtual_time_us": status.virtual_time_us,
        "outcomes": [
            {
                "check": outcome.check_name,
                "passed": outcome.is_passed,
                "reason": outcome.reason,
                "decided_at_us": outcome.decided_at_us,
            }
            for outcome in status.outcomes
        ],
    }
