"""HTTP checks use a local temporary server and never open a native picker."""
import http.client
import json
import pathlib
import sys
import tempfile
import threading
import unittest
from contextlib import contextmanager
from unittest.mock import patch

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
import server


class ServerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.instance = server.GameServer(0)
        cls.port = cls.instance.server_port
        cls.origin = f'http://127.0.0.1:{cls.port}'
        cls.thread = threading.Thread(target=cls.instance.serve_forever, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.instance.shutdown()
        cls.instance.server_close()
        cls.thread.join()

    def get(self, path, method='GET', headers=None, data=None):
        c = http.client.HTTPConnection('127.0.0.1', self.port, timeout=5)
        try:
            c.request(method, path, headers=headers or {}, body=data)
            r = c.getresponse()
            return r.status, r.getheader('Content-Type'), r.read()
        finally:
            c.close()

    def test_static(self):
        self.assertEqual(self.get('/')[0], 200)
        self.assertEqual(self.get('/cad/occt-import-js.wasm', 'HEAD')[:2], (200,'application/wasm'))
        self.assertEqual(self.get('/%2e%2e/server.py')[0], 404)
        self.assertEqual(self.get('/server.py')[0], 404)

    def test_native_rejects_external_origin_and_path(self):
        self.assertEqual(self.get(server.ENDPOINT, headers={'Origin':'https://other.invalid'})[0], 403)
        self.assertEqual(self.get(server.ENDPOINT, 'POST', {'Origin':self.origin})[0], 403)
        headers={'Origin':self.origin, 'X-Import-Token':self.instance.token}
        self.assertEqual(self.get(server.ENDPOINT, 'POST', headers, b'path=example')[0], 400)

    def test_native_protocol(self):
        status,_,body = self.get(server.ENDPOINT)
        self.assertEqual(status, 200)
        @contextmanager
        def pick(_):
            with tempfile.TemporaryDirectory() as temp:
                mock=pathlib.Path(temp) / 'mesh.stl'
                mock.write_bytes(b'model data')
                yield '整车.sldasm',mock
        headers={'Origin':self.origin,'X-Import-Token':json.loads(body)['token']}
        with patch.object(server,'choose_model',pick),patch.object(self.instance,'bridge',True):
            self.assertEqual(self.get(server.ENDPOINT,'POST',headers), (200,'model/stl',b'model data'))

    @unittest.skipUnless(server.detect_solidworks(), 'SOLIDWORKS interop not installed')
    def test_build_local_helper(self):
        with tempfile.TemporaryDirectory() as temp:
            binary = server.compile_helper(pathlib.Path(temp), server.detect_solidworks())
            self.assertGreater(binary.stat().st_size,1000)


if __name__ == '__main__':
    unittest.main()
