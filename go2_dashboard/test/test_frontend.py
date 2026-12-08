"""Tests verifying built offline React bundle exists, has zero CDN dependencies, and serves cleanly."""

import re
from pathlib import Path

from fastapi.testclient import TestClient

from go2_dashboard.server import create_app, resolve_static_dir


def test_static_react_bundle_built_and_offline_clean():
    static_dir = resolve_static_dir()
    assert static_dir is not None and static_dir.is_dir(), 'go2_dashboard/static/ directory missing'

    index_path = static_dir / 'index.html'
    assert index_path.is_file(), 'static/index.html missing — build React frontend first'
    html = index_path.read_text(encoding='utf-8')
    assert '<div id="root"></div>' in html
    assert 'Go2 Intelligent Tracking Console' in html

    # Ensure zero runtime external CDN dependencies
    assert not re.search(r'https?://', html, flags=re.IGNORECASE), 'External URL found in index.html'

    assets_dir = static_dir / 'assets'
    assert assets_dir.is_dir(), 'static/assets/ directory missing'
    js_files = list(assets_dir.glob('*.js'))
    css_files = list(assets_dir.glob('*.css'))
    assert js_files, 'No compiled JS bundle in static/assets/'
    assert css_files, 'No compiled CSS bundle in static/assets/'

    for asset in [*js_files, *css_files]:
        text = asset.read_text(encoding='utf-8', errors='ignore')
        assert len(text) > 100
        assert 'cdn.jsdelivr' not in text and 'unpkg.com' not in text and 'fonts.googleapis.com' not in text


def test_fastapi_serves_react_spa_and_assets():
    app = create_app(mock_mode=True, runtime_mode='mock')
    with TestClient(app) as client:
        root_resp = client.get('/')
        assert root_resp.status_code == 200
        assert 'text/html' in root_resp.headers['content-type']
        assert '<div id="root"></div>' in root_resp.text

        # Verify every /assets/... referenced in index.html serves 200 OK
        asset_refs = re.findall(r'(/assets/[^"\']+)', root_resp.text)
        assert asset_refs, 'Expected /assets/ references in built index.html'
        for ref in asset_refs:
            res = client.get(ref)
            assert res.status_code == 200, f'Failed to fetch {ref}'
            assert len(res.content) > 100
