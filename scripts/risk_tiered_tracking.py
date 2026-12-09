"""One public off/full switch for experiment entry points."""
from mc2p.motion_nav.fixed_route import (
    RiskTieredTrackingConfig, FULL_RISK_TIERED_TRACKING,
)
from mc2p.motion_nav.route_admission import RouteAdmitter


def add_risk_tiered_tracking_argument(parser):
    parser.add_argument("--risk-tiered-tracking", choices=("off", "full"), default="off")


def tracking_admitter(setting="off"):
    if setting not in ("off", "full"):
        raise ValueError("risk_tiered_tracking must be off or full")
    return RouteAdmitter(risk_tiered_tracking=(FULL_RISK_TIERED_TRACKING
        if setting == "full" else RiskTieredTrackingConfig()))


def fabric_tracking_setting(setting=None):
    # Fabric's existing launcher passes probe configuration to its isolated
    # worker through the environment. This adapter remains outside mc2p/.
    if setting is None:
        import os
        setting = os.environ.get("MC2P_RISK_TIERED_TRACKING", "off")
    if setting not in ("off", "full"):
        raise ValueError("risk_tiered_tracking must be off or full")
    return setting
