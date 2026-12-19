"""Read-only scoring adapter checks. Use a private scratch volume for small fixtures."""
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from . import stream_eval as se
from .stream_delta import checked_payload
from rebuild import merged_stream as ms, split_storage as ss


class Split(unittest.TestCase):
    def setUp(self):
        self.root=Path(self.enterContext(TemporaryDirectory())).resolve()
        self.slot=self.root/'slot'
        self.slot.mkdir()
        self.enterContext(patch.object(ss,'binding',return_value=self.slot))
        (self.root/ss.BIND).write_bytes(b'x'*32)
        self.xyz=np.arange(63,dtype='<f4').reshape(-1,3)
        for name,part in zip(ms.INPUTS,(self.xyz[:13],self.xyz[13:])):
            (self.root/name).write_bytes(ms.header(len(part))+part.tobytes())
        self.merged=ms.header(len(self.xyz))+self.xyz.tobytes()
        self.sha=hashlib.sha256(self.merged).hexdigest()
        index=ms.build(self.root)
        (self.slot/ms.INDEX).write_bytes(index)
        (self.root/'summary.json').write_text(json.dumps(dict(merged_index_sha256=
                hashlib.sha256(index).hexdigest(),merged_sha256=self.sha)))

    def test_real_resolver_and_split_payload(self):
        product=se.merged_output(self.root)
        with product.open('rb') as fp:
            self.assertTrue(fp.seekable())
            fp.seek(len(ms.header(21))+12*13-7)
            self.assertEqual(fp.read(19),self.xyz.tobytes()[149:168])
        np.testing.assert_array_equal(np.vstack(list(se.blocks(product,5))),self.xyz)
        payload=hashlib.sha256()
        self.assertEqual(checked_payload(product,self.sha,[payload]),21)
        self.assertEqual(payload.digest(),hashlib.sha256(self.xyz).digest())

    def test_release_outside_storage(self):
        from .stream_safety import verify_release
        release=self.root/'separate'
        release.mkdir()
        entry=release/'app.txt'
        entry.write_bytes(b'example')
        receipt=release/'files.json'
        receipt.write_text(json.dumps({entry.name:se.sha(entry)}))
        expected=se.sha(receipt)
        self.assertEqual(verify_release(self.root,expected,release),1)
        with self.assertRaises(ValueError):
            verify_release(self.root,'0'*64,release)
        entry.write_bytes(b'different')
        with self.assertRaises(ValueError):
            verify_release(self.root,expected,release)

    def test_mutated_source(self):
        product=se.merged_output(self.root)
        with (self.root/'mobile.ply').open('r+b') as f:
            f.seek(-1,2)
            f.write(b'!')
        with self.assertRaises(OSError):
            checked_payload(product,self.sha,[])

    def test_missing_marker_or_index(self):
        (self.root/ss.BIND).unlink()
        with self.assertRaises(ValueError):
            se.merged_output(self.root)
        (self.root/ss.BIND).write_bytes(b'x'*32)
        (self.slot/ms.INDEX).unlink()
        with self.assertRaises(FileNotFoundError):
            se.merged_output(self.root)

    def test_ambiguous_or_changed_index(self):
        fake=self.root/'merged.ply'
        fake.write_bytes(self.merged)
        with self.assertRaises(ValueError):
            se.merged_output(self.root)
        fake.unlink()
        with (self.slot/ms.INDEX).open('ab') as fp:
            fp.write(b' ')
        with self.assertRaises(ValueError):
            se.merged_output(self.root)
