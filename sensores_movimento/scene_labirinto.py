"""Labirinto de dois patios laterais com passagens em alturas alternadas."""
if __package__:
    from .planner3d import Box, Sphere
else:
    from planner3d import Box, Sphere


def build():
    # A travessia central passa sob duas vigas e sobre o muro baixo.
    obstacles = [
        ("viga_sul", Box((0.0, 5.5, 5.6), (10.8, 6.2, 6.7))),
        ("viga_norte", Box((9.2, 13.8, 5.6), (20.0, 14.5, 6.7))),
        ("muro_central", Box((4.2, 9.7, 0.0), (15.8, 10.3, 3.1))),
        ("torre_oeste", Box((4.2, 9.7, 3.1), (5.0, 10.3, 8.0))),
        ("torre_leste", Box((15.0, 9.7, 3.1), (15.8, 10.3, 8.0))),
    ]

    # Cada patio ocupa um triangulo. Os dois sao simetricos por meia volta.
    # Intervalos de altura em metros deixam corredores por cima ou por baixo.
    profiles = (
        ((0.0, 8.0),),
        ((0.0, 2.4), (5.7, 8.0)),
        ((0.0, 4.8),),
        ((0.0, 1.3), (3.9, 8.0)),
    )
    for side, sign in (("sudeste", 1), ("noroeste", -1)):
        for row in range(5):
            y = 10.0 + sign * (-8.9 + row * 2.7)
            for col in range(row, 5):
                x = 10.0 + sign * (-2.5 + col * 2.7)
                name = f"{side}_{row}_{col}"
                profile = profiles[(col + 2 * row) % len(profiles)]
                if row == col == 2:
                    # Acesso ao centro para as fileiras de tras da grade.
                    profile = ((0.0, 1.7),)
                for level, (bottom, top) in enumerate(profile):
                    post = Box((x - 0.4, y - 0.4, bottom), (x + 0.4, y + 0.4, top))
                    obstacles.append((f"pilar_{name}_{level}", post))
                if col < 4:
                    mid = x + sign * 1.35
                    if (row + col) % 2 == 0:
                        obstacles.append((f"esfera_{name}", Sphere((mid, y, 4.0), 0.65)))
                    else:
                        wall = Box((mid - 0.95, y - 0.25, 0.0), (mid + 0.95, y + 0.25, 2.8))
                        obstacles.append((f"muro_{name}", wall))
    return obstacles


OBSTACLES = build()
