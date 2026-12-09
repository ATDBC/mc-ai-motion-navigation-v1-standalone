"""具名模拟传输配置；CalculatorBackend 自身仍保持旧默认。"""
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class SimTransport:
    name: str
    action_timing_v3: bool
    owner_timeout_ns: int

    def backend_options(self) -> dict:
        return {'action_timing_v3': True} if self.action_timing_v3 else {}


legacy_sim_transport = SimTransport('legacy', False, 500_000_000)
production_transport = SimTransport('production', True, 5_000_000_000)
