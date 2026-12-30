#![doc = include_str!("../../docs/io.md")]
#![forbid(unsafe_code)]
pub mod board_shell;
pub mod component_pose;
pub mod footprint_family;
pub mod footprint_inspect;
pub mod footprint_land;
pub mod footprint_spec;
pub mod model_mesh;
pub mod step_geometry;
mod step_planar_repair;
mod step_unit_preflight;
#[doc(hidden)]
pub mod strict_json;
pub mod topology;

#[derive(Debug)]
pub struct EngineError(EngineErrorKind);

#[derive(Debug)]
enum EngineErrorKind {
    Message(String),
    Parse(ParseError),
}

impl EngineError {
    pub fn new(message: impl Into<String>) -> Self {
        Self(EngineErrorKind::Message(message.into()))
    }

    /// The original syntax error when the failure came from the S-expression reader.
    pub fn parse_error(&self) -> Option<&ParseError> {
        match &self.0 {
            EngineErrorKind::Parse(error) => Some(error),
            EngineErrorKind::Message(_) => None,
        }
    }
}

impl From<ParseError> for EngineError {
    fn from(error: ParseError) -> Self {
        Self(EngineErrorKind::Parse(error))
    }
}

impl std::fmt::Display for EngineError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match &self.0 {
            EngineErrorKind::Message(message) => f.write_str(message),
            EngineErrorKind::Parse(error) => error.fmt(f),
        }
    }
}

impl std::error::Error for EngineError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        self.parse_error().map(|error| error as _)
    }
}

pub const MAX_INPUT_BYTES: usize = 256 * 1024 * 1024;
const MAX_TOKENS: usize = 5_000_000;
const MAX_NODES: usize = 2_000_000;
const MAX_DEPTH: usize = 512;

mod parser;
pub use parser::{
    AtomSpan, ParseError, ParseErrorCode, ParseLimits, parse_document,
    parse_document_with_atom_spans, parse_document_with_lexical_evidence,
    parse_document_with_lexical_evidence_and_limits, parse_document_with_limits,
};

fn sha256_hex(bytes: &[u8]) -> String {
    use sha2::{Digest, Sha256};
    format!("{:x}", Sha256::digest(bytes))
}

#[derive(Debug)]
pub enum SourceNode {
    Atom(String),
    List(Vec<SourceNode>),
}

type Sexp = SourceNode;

impl SourceNode {
    pub fn items(&self) -> Option<&[Sexp]> {
        match self {
            Self::List(items) => Some(items),
            Self::Atom(_) => None,
        }
    }

    pub fn atom(&self) -> Option<&str> {
        match self {
            Self::Atom(value) => Some(value),
            Self::List(_) => None,
        }
    }

    pub fn head(&self) -> Option<&str> {
        self.items()?.first()?.atom()
    }

    pub fn child(&self, name: &str) -> Option<&Sexp> {
        self.items()?
            .iter()
            .skip(1)
            .find(|item| item.head() == Some(name))
    }

    pub fn children<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a Sexp> + 'a {
        self.items()
            .into_iter()
            .flat_map(|items| items.iter().skip(1))
            .filter(move |item| item.head() == Some(name))
    }

    pub fn value_at(&self, index: usize) -> Option<&str> {
        self.items()?.get(index)?.atom()
    }
}
