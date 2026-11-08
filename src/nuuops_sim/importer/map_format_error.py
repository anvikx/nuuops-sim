class MapFormatError(Exception):
    """The map file breaks the 2D-Map-Ex4 format.

    Callers show this to the operator as a bad input file, unlike a bug in the importer.
    """

    def __init__(self, line_number: int, reason: str) -> None:
        super().__init__(f"map line {line_number}: {reason}")
        self.line_number = line_number
        self.reason = reason
