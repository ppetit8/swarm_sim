import boids


def test_generate_random_obstacles():
    obs = boids.generate_random_obstacles(300, 300, 3, 10, 20)
    assert isinstance(obs, list)
    assert len(obs) == 3
    # ensure obstacles don't overlap (basic sanity)
    for i in range(len(obs)):
        for j in range(i + 1, len(obs)):
            ox, oy, orad = obs[i]
            ox2, oy2, orad2 = obs[j]
            assert boids.dist(ox, oy, ox2, oy2) >= (orad + orad2)


def test_spawn_drones_small():
    # temporarily shrink the world and remove obstacles for deterministic spawning
    old_w, old_h = boids.WIDTH, boids.HEIGHT
    old_obs = boids.OBSTACLES
    boids.WIDTH, boids.HEIGHT = 200, 200
    boids.OBSTACLES = []

    drones = boids.spawn_drones(5)
    assert isinstance(drones, list)
    # we expect at least one drone to be spawned; with small N we should get all
    assert len(drones) >= 1
    for d in drones:
        assert 0 <= d.x <= boids.WIDTH
        assert 0 <= d.y <= boids.HEIGHT

    # restore globals
    boids.OBSTACLES = old_obs
    boids.WIDTH, boids.HEIGHT = old_w, old_h
