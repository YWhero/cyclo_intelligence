"""SW UI proxy for the LeRobot container's observation-only target tracker."""

import json
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel, Field


router = APIRouter(prefix='/tc-act')
TRACKER_URL = 'http://127.0.0.1:7122'


class SelectTarget(BaseModel):
    frame_id: str = Field(min_length=1, max_length=64)
    point: list[float] | None = Field(default=None, min_length=2, max_length=2)
    box: list[float] | None = Field(default=None, min_length=4, max_length=4)


def tracker_request(path, payload=None):
    request = Request(TRACKER_URL + path, headers={'Content-Type': 'application/json'},
                      data=None if payload is None else json.dumps(payload).encode())
    try:
        with urlopen(request, timeout=3) as response:
            return json.loads(response.read())
    except HTTPError as error:
        try:
            detail = json.loads(error.read()).get('detail', str(error))
        except ValueError:
            detail = str(error)
        raise HTTPException(error.code, detail) from error
    except (URLError, TimeoutError) as error:
        raise HTTPException(503, 'LeRobot target tracker is unavailable. Start the LeRobot Docker backend.') from error


@router.get('/status')
def status():
    try:
        return tracker_request('/status')
    except HTTPException as error:
        return {'available': False, 'state': 'unavailable', 'error': error.detail}


@router.get('/frame')
def frame():
    return tracker_request('/frame')


@router.post('/select', status_code=202)
def select(request: SelectTarget):
    return tracker_request('/select', request.model_dump(exclude_none=True))


@router.post('/clear')
def clear():
    return tracker_request('/clear', {})
