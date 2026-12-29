#![doc = include_str!("../README.md")]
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
pub struct EngineError(String);

impl EngineError {
    pub fn new(message: impl Into<String>) -> Self {
        Self(message.into())
    }
}

impl std::fmt::Display for EngineError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for EngineError {}

pub const MAX_INPUT_BYTES: usize = 256 * 1024 * 1024;
const MAX_TOKENS: usize = 5_000_000;
const MAX_NODES: usize = 2_000_000;
const MAX_DEPTH: usize = 512;

#[derive(Debug)]
pub struct ParseError(String);

impl ParseError {
    fn new(message: impl Into<String>) -> Self {
        Self(message.into())
    }
}

impl std::fmt::Display for ParseError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for ParseError {}

fn sha256_hex(bytes: &[u8]) -> String {
    use sha2::{Digest, Sha256};
    format!("{:x}", Sha256::digest(bytes))
}

#[derive(Debug, Clone)]
enum Token {
    Open,
    Close,
    Value(String),
    QuotedValue(String),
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

fn lex(input: &[u8]) -> Result<Vec<Token>, ParseError> {
    let mut tokens = Vec::new();
    let mut cursor = if input.starts_with(&[0xEF, 0xBB, 0xBF]) {
        3
    } else {
        0
    };

    while cursor < input.len() {
        match input[cursor] {
            b' ' | b'\t' | b'\r' | b'\n' => cursor += 1,
            b';' => {
                while cursor < input.len() && input[cursor] != b'\n' {
                    cursor += 1;
                }
            }
            b'(' => {
                tokens.push(Token::Open);
                cursor += 1;
            }
            b')' => {
                tokens.push(Token::Close);
                cursor += 1;
            }
            b'"' => tokens.push(Token::QuotedValue(read_quoted(input, &mut cursor)?)),
            _ => {
                let start = cursor;
                while cursor < input.len()
                    && !matches!(
                        input[cursor],
                        b' ' | b'\t' | b'\r' | b'\n' | b'(' | b')' | b';'
                    )
                {
                    cursor += 1;
                }
                if start == cursor {
                    return Err(ParseError::new("invalid token at input boundary"));
                }
                let value = std::str::from_utf8(&input[start..cursor])
                    .map_err(|_| ParseError::new("board file contains invalid UTF-8"))?;
                tokens.push(Token::Value(value.to_owned()));
            }
        }
        if tokens.len() > MAX_TOKENS {
            return Err(ParseError::new(format!(
                "board file exceeds the token limit ({MAX_TOKENS})"
            )));
        }
    }
    Ok(tokens)
}

fn read_quoted(input: &[u8], cursor: &mut usize) -> Result<String, ParseError> {
    *cursor += 1;
    let mut output = Vec::new();
    while *cursor < input.len() {
        match input[*cursor] {
            b'"' => {
                *cursor += 1;
                return String::from_utf8(output)
                    .map_err(|_| ParseError::new("quoted value decodes to invalid UTF-8"));
            }
            b'\\' => {
                *cursor += 1;
                let escaped = *input
                    .get(*cursor)
                    .ok_or_else(|| ParseError::new("unterminated escape in quoted value"))?;
                *cursor += 1;
                match escaped {
                    b'n' => output.push(b'\n'),
                    b'r' => output.push(b'\r'),
                    b't' => output.push(b'\t'),
                    b'"' => output.push(b'"'),
                    b'\\' => output.push(b'\\'),
                    b'x' => {
                        let high = input
                            .get(*cursor)
                            .copied()
                            .and_then(hex_value)
                            .ok_or_else(|| ParseError::new("invalid hexadecimal escape"))?;
                        let low = input
                            .get(*cursor + 1)
                            .copied()
                            .and_then(hex_value)
                            .ok_or_else(|| ParseError::new("invalid hexadecimal escape"))?;
                        output.push((high << 4) | low);
                        *cursor += 2;
                    }
                    b'0'..=b'7' => {
                        let first = escaped - b'0';
                        let second = input
                            .get(*cursor)
                            .copied()
                            .filter(|value| (b'0'..=b'7').contains(value))
                            .ok_or_else(|| ParseError::new("invalid octal escape"))?
                            - b'0';
                        let third = input
                            .get(*cursor + 1)
                            .copied()
                            .filter(|value| (b'0'..=b'7').contains(value))
                            .ok_or_else(|| ParseError::new("invalid octal escape"))?
                            - b'0';
                        output.push((first << 6) | (second << 3) | third);
                        *cursor += 2;
                    }
                    _ => return Err(ParseError::new("unsupported escape in quoted value")),
                }
            }
            byte => {
                output.push(byte);
                *cursor += 1;
            }
        }
    }
    Err(ParseError::new("unterminated quoted value"))
}

fn hex_value(value: u8) -> Option<u8> {
    match value {
        b'0'..=b'9' => Some(value - b'0'),
        b'a'..=b'f' => Some(value - b'a' + 10),
        b'A'..=b'F' => Some(value - b'A' + 10),
        _ => None,
    }
}

fn parse_one(
    tokens: &[Token],
    cursor: &mut usize,
    depth: usize,
    nodes: &mut usize,
) -> Result<Sexp, ParseError> {
    if depth > MAX_DEPTH {
        return Err(ParseError::new(format!(
            "S-expression nesting exceeds the depth limit ({MAX_DEPTH})"
        )));
    }
    *nodes += 1;
    if *nodes > MAX_NODES {
        return Err(ParseError::new(format!(
            "board file exceeds the node limit ({MAX_NODES})"
        )));
    }
    let token = tokens
        .get(*cursor)
        .ok_or_else(|| ParseError::new("unexpected end of board file"))?;
    *cursor += 1;
    match token {
        Token::Value(value) | Token::QuotedValue(value) => Ok(Sexp::Atom(value.clone())),
        Token::Close => Err(ParseError::new("unexpected closing parenthesis")),
        Token::Open => {
            let mut items = Vec::new();
            loop {
                match tokens.get(*cursor) {
                    Some(Token::Close) => {
                        *cursor += 1;
                        return Ok(Sexp::List(items));
                    }
                    None => return Err(ParseError::new("unclosed list in board file")),
                    _ => items.push(parse_one(tokens, cursor, depth + 1, nodes)?),
                }
            }
        }
    }
}

pub fn parse_document(input: &[u8]) -> Result<Sexp, ParseError> {
    parse_document_with_lexical_evidence(input).map(|(document, _)| document)
}

pub fn parse_document_with_lexical_evidence(input: &[u8]) -> Result<(Sexp, bool), ParseError> {
    if input.len() > MAX_INPUT_BYTES {
        return Err(ParseError::new(format!(
            "board file exceeds the size limit ({} bytes)",
            MAX_INPUT_BYTES
        )));
    }
    let tokens = lex(input)?;
    let mut cursor = 0;
    let mut nodes = 0;
    let root = parse_one(&tokens, &mut cursor, 0, &mut nodes)?;
    if cursor != tokens.len() {
        return Err(ParseError::new("unexpected content after board document"));
    }
    let mut heads: Vec<Option<&str>> = Vec::new();
    let mut quoted_type_filter_tokens = false;
    for token in &tokens {
        match token {
            Token::Open => heads.push(None),
            Token::Close => {
                heads.pop();
            }
            Token::Value(value) | Token::QuotedValue(value) => {
                let footprint_parent = heads.len() >= 2
                    && matches!(heads[heads.len() - 2], Some("footprint" | "module"));
                let attribute_record = matches!(heads.last(), Some(Some("attr")))
                    || (matches!(heads.last(), Some(None)) && value == "attr");
                let filter_structure_head = matches!(heads.last(), Some(None))
                    && matches!(
                        value.as_str(),
                        "kicad_pcb" | "footprint" | "module" | "uuid"
                    );
                if matches!(token, Token::QuotedValue(_))
                    && (filter_structure_head || (footprint_parent && attribute_record))
                {
                    quoted_type_filter_tokens = true;
                }
                if let Some(head) = heads.last_mut() {
                    if head.is_none() {
                        *head = Some(value);
                    }
                }
            }
        }
    }
    Ok((root, quoted_type_filter_tokens))
}
