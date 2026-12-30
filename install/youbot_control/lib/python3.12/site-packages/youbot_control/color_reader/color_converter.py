class ColorConverter:

    TILE_ORDER = [
        "TILE_01",
        "TILE_02",
        "TILE_03",
        "TILE_04",
        "TILE_05",
        "TILE_06",
        "TILE_07",
        "TILE_08"
    ]

    def convert(self, results):

        if not all(tile in results for tile in self.TILE_ORDER):
            raise ValueError("Missing tile results")

        colors = [
            results[tile]["color"]
            for tile in self.TILE_ORDER
        ]

        return {
            "pickup_order": colors[:4],
            "destination_order": colors[4:]
        }