class SequenceValidator:

    VALID_COLORS = {
        "RED",
        "GREEN",
        "BLUE",
        "YELLOW"
    }

    def validate(self, sequence):

        if not isinstance(sequence, dict):
            raise ValueError("Invalid sequence structure")

        pickup = sequence.get("pickup_order")
        destination = sequence.get("destination_order")

        if not isinstance(pickup, list) or len(pickup) != 4:
            raise ValueError("Pickup sequence must contain exactly 4 colors")

        if not isinstance(destination, list) or len(destination) != 4:
            raise ValueError("Destination sequence must contain exactly 4 colors")

        for color in pickup + destination:

            if color not in self.VALID_COLORS:
                raise ValueError(f"Invalid or unknown color: {color}")

        if set(pickup) != self.VALID_COLORS:
            raise ValueError(
                "Pickup sequence must contain each color exactly once"
            )

        if set(destination) != self.VALID_COLORS:
            raise ValueError(
                "Destination sequence must contain each color exactly once"
            )

        return True