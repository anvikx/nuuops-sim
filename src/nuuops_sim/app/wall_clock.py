from datetime import UTC, datetime


class WallClock:
    """Real time for Orion-LD observedAt stamps. NuuOps compares them with its own wall clock."""

    def now(self) -> datetime:
        # The one wall time read in the app: virtual time would fail the NuuOps freshness check.
        return datetime.now(UTC)  # noqa: TID251
