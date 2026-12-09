"""New request scheduling audited by frozen full-scan prefix semantics."""
from mc2p.motion_nav import exploration_search as search
from tests.motion_nav import exploration_search_reference as frozen


class FullScanClient(search.ExplorationSearchClient):
    def _refresh(self,changes,adopting=False):
        # Request triggers intentionally changed. Keep those rules shared while
        # the frozen algorithm independently recomputes the effective prefix.
        full=object.__new__(frozen.ExplorationSearchClient)
        full.__dict__=self.__dict__.copy()
        full._confirmed=set(self._confirmed);full._mismatched=set(self._mismatched)
        full.last_parts_ns=dict(self.last_parts_ns)
        full.diagnostics=dict(self.diagnostics,advances=list(self.diagnostics['advances']))
        frozen.ExplorationSearchClient._refresh(full,changes,adopting)
        result=super()._refresh(changes,adopting)
        for name in ('_prefix_boundary','_valid_boundary','_invalid_from','_suffix_valid','_confirmed','_mismatched'):
            if getattr(full,name)!=getattr(self,name):raise AssertionError(('full-scan prefix mismatch',name))
        for name in ('_prefix_points','_questions','_prefix_faces','_all_known'):
            if getattr(full,name)()!=getattr(self,name)():raise AssertionError(('full-scan published mismatch',name))
        return result
