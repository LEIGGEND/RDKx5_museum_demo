"""Data-access adapters for the museum annotator GUI.

This subpackage isolates every I/O detail (file paths, YAML parsing,
catalog-of-truth lookups, semantic-map validation) from the GUI itself.
Each adapter is a pure-Python module - no ``rclpy`` import, no ROS
runtime dependency - so it can be exercised offline, in tests, and from
the standalone Tk shell alike.

Three adapters are exposed:

* :mod:`.map_adapter` - parses ``museum_map.yaml`` and yields the
  image path (relative to the map directory), the resolution in
  metres/pixel and the world-frame origin ``[x, y, theta]``.
* :mod:`.catalog_adapter` - reads
  ``museum_guide.ros__parameters.exhibit_ids`` and exposes a
  membership check :func:`is_known_exhibit_id`.
* :mod:`.semantic_map_adapter` - thin re-export of
  :func:`museum_pointing_selector.annotation_loader.load_annotations`
  so the GUI never reaches into another package's internals.
"""

from .catalog_adapter import (
    Catalog,
    CatalogAdapterError,
    is_known_exhibit_id,
    load_catalog,
)
from .map_adapter import MapAdapterError, MapMetadata, load_map_metadata
from .semantic_map_adapter import (
    ExhibitAnnotation,
    ExhibitPose,
    ExhibitRegion,
    SemanticMapAdapterError,
    SemanticMapError,
    load_semantic_map,
    load_semantic_map_from_loader,
)

__all__ = [
    "Catalog",
    "CatalogAdapterError",
    "ExhibitAnnotation",
    "ExhibitPose",
    "ExhibitRegion",
    "MapAdapterError",
    "MapMetadata",
    "SemanticMapAdapterError",
    "SemanticMapError",
    "is_known_exhibit_id",
    "load_catalog",
    "load_map_metadata",
    "load_semantic_map",
    "load_semantic_map_from_loader",
]
