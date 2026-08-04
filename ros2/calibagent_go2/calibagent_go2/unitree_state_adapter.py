"""S11 boundary: vendor state mapping is unavailable until its contract is pinned."""


class VendorContractUnavailable(RuntimeError):
    pass


def create_unitree_state_adapter() -> None:
    raise VendorContractUnavailable(
        "Unitree SDK/bridge commit and message contract are not frozen; S11 remains disabled"
    )
