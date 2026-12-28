from e06_diag import diagnostic_level
for level in range(4):
    assert diagnostic_level(level)==level
    assert diagnostic_level(bytes([level]))==level
    assert diagnostic_level(bytearray([level]))==level
    assert diagnostic_level(memoryview(bytes([level])))==level
for bad in (b'',b'\x00\x01',b'\xff',4,-1,'0',0.5):
    try:diagnostic_level(bad)
    except (ValueError,TypeError):pass
    else:raise AssertionError(f"invalid level accepted: {bad!r}")
print('Diagnostic level: 16 valid and 8 invalid cases passed')
