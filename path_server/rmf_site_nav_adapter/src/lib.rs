// Copyright 2026 Open Source Robotics Foundation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

use std::path::Path;

pub use hetpibt;
pub use mapf;
pub use rmf_site_format;

pub mod guided;
pub mod masking;
pub mod polygon;

pub use guided::{
    extract_guided_graph, ExtractedGuidedGraph, GuidedGraphFilter, GuidedLaneEdge, GuidedLocation,
};
pub use masking::{CommittedPath, OccupancyGridView};
pub use polygon::{extract_polygon_nav, ExtractedPolygonNav, PolygonNavFilter};

#[derive(Debug, thiserror::Error)]
pub enum AdapterError {
    #[error("failed to read site file '{path}': {source}")]
    Io {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("failed to parse site JSON: {0}")]
    Parse(#[from] serde_json::Error),
    #[error("level '{0}' not found in site")]
    LevelNotFound(String),
    #[error("nav graph '{0}' not found in site")]
    GraphNotFound(String),
    #[error("anchor {0} referenced by navigation element does not exist in site")]
    MissingAnchor(u32),
}

pub fn load_site(path: impl AsRef<Path>) -> Result<rmf_site_format::Site, AdapterError> {
    let path_ref = path.as_ref();
    let bytes = std::fs::read(path_ref).map_err(|source| AdapterError::Io {
        path: path_ref.display().to_string(),
        source,
    })?;
    load_site_from_bytes(&bytes)
}

pub fn load_site_from_bytes(bytes: &[u8]) -> Result<rmf_site_format::Site, AdapterError> {
    Ok(rmf_site_format::Site::from_bytes_json(bytes)?)
}

pub(crate) fn resolve_level_id(
    site: &rmf_site_format::Site,
    level_name: Option<&str>,
) -> Result<Option<u32>, AdapterError> {
    let Some(name) = level_name else {
        return Ok(None);
    };
    site.levels
        .iter()
        .find(|(_, level)| level.properties.name.0 == name)
        .map(|(&id, _)| Some(id))
        .ok_or_else(|| AdapterError::LevelNotFound(name.to_string()))
}

pub(crate) fn resolve_graph_id(
    site: &rmf_site_format::Site,
    graph_id: Option<u32>,
    graph_name: Option<&str>,
) -> Result<Option<u32>, AdapterError> {
    if let Some(id) = graph_id {
        return Ok(Some(id));
    }
    let Some(name) = graph_name else {
        return Ok(None);
    };
    site.navigation
        .guided
        .graphs
        .iter()
        .find(|(_, graph)| graph.name.0 == name)
        .map(|(&id, _)| Some(id))
        .ok_or_else(|| AdapterError::GraphNotFound(name.to_string()))
}
