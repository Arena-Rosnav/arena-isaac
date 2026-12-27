import threading

from arena_isaac import progress


def test_cache_growth_is_reported_and_a_quiet_cache_is_not(tmp_path):
    reported = threading.Event()
    stop = threading.Event()
    watcher = threading.Thread(target=progress.watch, args=([tmp_path], reported.set, stop, 0.05))
    watcher.start()
    try:
        assert not reported.wait(0.5)
        (tmp_path / "shader").write_bytes(b"compiled")
        assert reported.wait(5.0)
        reported.clear()
        with (tmp_path / "shader").open("ab") as grown:
            grown.write(b"more")
        assert reported.wait(5.0)
    finally:
        stop.set()
        watcher.join(5.0)
    assert not watcher.is_alive()


def test_cache_roots_follow_the_isaac_install(tmp_path):
    roots = progress.cache_roots({"HOME": "/home/user", "CARB_APP_PATH": str(tmp_path)})
    assert tmp_path / "cache" in roots
    assert progress.cache_state([tmp_path / "missing"]) == (0, 0)


def test_a_filled_cache_is_no_first_start(tmp_path):
    assert progress.is_first_start([tmp_path])
    with (tmp_path / "materials").open("wb") as cache:
        cache.truncate(progress.FILLED_BYTES)
    assert not progress.is_first_start([tmp_path])
