"""Turn a completed camera observation into a station result."""


def classify_marker(expected_id: int, observed_ids: list[int] | None) -> str:
    """Classify the IDs from the station's observation window."""
    if observed_ids is None:
        return 'camera_no_data'
    if not observed_ids:
        return 'marker_not_detected'
    if expected_id in observed_ids:
        return 'marker_ok'
    return 'marker_mismatch'


def station_result(
    station: str,
    expected_id: int,
    observed_ids: list[int] | None,
    evidence_image: str | None,
) -> dict:
    """Keep the inspection outcome and the observation that produced it together."""
    return {
        'station': station,
        'expected_id': expected_id,
        'observed_ids': observed_ids,
        'status': classify_marker(expected_id, observed_ids),
        'evidence_image': evidence_image,
    }
