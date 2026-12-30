//! Single-pass S-expression reader. Only the unfinished lists and the
//! requested output survive between tokens.
use super::{MAX_DEPTH, MAX_INPUT_BYTES, MAX_NODES, MAX_TOKENS, SourceNode};

/// Limits for a single S-expression document. Values over the defaults
/// are clamped to the corresponding default. The root has depth zero.
/// Each parenthesis and each atom costs one token. Lists and atoms are nodes.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ParseLimits {
    pub max_input_bytes: usize,
    pub max_tokens: usize,
    pub max_nodes: usize,
    pub max_depth: usize,
}

impl Default for ParseLimits {
    fn default() -> Self {
        Self {
            max_input_bytes: MAX_INPUT_BYTES,
            max_tokens: MAX_TOKENS,
            max_nodes: MAX_NODES,
            max_depth: MAX_DEPTH,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[non_exhaustive]
pub enum ParseErrorCode {
    InputLimit,
    TokenLimit,
    NodeLimit,
    DepthLimit,
    InvalidUtf8,
    InvalidEscape,
    OctalOverflow,
    UnterminatedString,
    UnexpectedEnd,
    UnexpectedClose,
    UnclosedList,
    TrailingContent,
}

#[derive(Debug)]
pub struct ParseError {
    code: ParseErrorCode,
    offset: usize,
    message: String,
}

impl ParseError {
    fn new(code: ParseErrorCode, offset: usize, message: impl Into<String>) -> Self {
        Self {
            code,
            offset,
            message: message.into(),
        }
    }

    pub fn code(&self) -> ParseErrorCode {
        self.code
    }

    /// Zero-based byte offset in the original input, including a possible BOM.
    /// Points to the token or escape start, or the input length at EOF.
    /// For a byte limit it identifies the first byte outside the budget.
    pub fn byte_offset(&self) -> usize {
        self.offset
    }
}

impl std::fmt::Display for ParseError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for ParseError {}

/// Original source bytes for one atom, including quotes when present.
/// The start is inclusive and the end is exclusive.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct AtomSpan {
    pub start: usize,
    pub end: usize,
    pub quoted: bool,
}

pub fn parse_document(input: &[u8]) -> Result<SourceNode, ParseError> {
    parse_document_with_limits(input, ParseLimits::default())
}

/// Parse using tighter limits, checked before decoding each atom.
pub fn parse_document_with_limits(
    input: &[u8],
    limits: ParseLimits,
) -> Result<SourceNode, ParseError> {
    parse_document_with_lexical_evidence_and_limits(input, limits).map(|(root, _)| root)
}

pub fn parse_document_with_lexical_evidence(
    input: &[u8],
) -> Result<(SourceNode, bool), ParseError> {
    parse_document_with_lexical_evidence_and_limits(input, ParseLimits::default())
}

/// Also flag quoted structural or footprint attribute tokens for type filtering.
pub fn parse_document_with_lexical_evidence_and_limits(
    input: &[u8],
    limits: ParseLimits,
) -> Result<(SourceNode, bool), ParseError> {
    parse(input, limits, None)
}

/// Return one span per atom in depth-first source order. Other entry points
/// omit this side table. Raw spelling is available as `&input[span.start..span.end]`.
pub fn parse_document_with_atom_spans(
    input: &[u8],
    limits: ParseLimits,
) -> Result<(SourceNode, Vec<AtomSpan>), ParseError> {
    let mut spans = Vec::new();
    let (root, _) = parse(input, limits, Some(&mut spans))?;
    Ok((root, spans))
}

#[derive(Default)]
struct List {
    items: Vec<SourceNode>,
    // The original filter looks at the first direct atom, even after a sublist.
    first_atom: Option<Head>,
}

#[derive(Clone, Copy)]
enum Head {
    Footprint,
    Attr,
    Other,
}

fn parse(
    input: &[u8],
    limits: ParseLimits,
    mut spans: Option<&mut Vec<AtomSpan>>,
) -> Result<(SourceNode, bool), ParseError> {
    use ParseErrorCode::*;
    let bytes = limits.max_input_bytes.min(MAX_INPUT_BYTES);
    if input.len() > bytes {
        return Err(ParseError::new(
            InputLimit,
            bytes,
            format!("board file exceeds the size limit ({bytes} bytes)"),
        ));
    }
    let tokens = limits.max_tokens.min(MAX_TOKENS);
    let nodes = limits.max_nodes.min(MAX_NODES);
    let depth = limits.max_depth.min(MAX_DEPTH);
    let mut cursor = if input.starts_with(&[0xEF, 0xBB, 0xBF]) {
        3
    } else {
        0
    };
    let mut stack: Vec<List> = Vec::new();
    let mut root = None;
    let mut quoted_filter = false;
    let mut token_count = 0;
    let mut node_count = 0;
    while cursor < input.len() {
        let start = cursor;
        let byte = input[cursor];
        cursor += 1;
        match byte {
            b' ' | b'\t' | b'\r' | b'\n' => continue,
            b';' => {
                while cursor < input.len() && input[cursor] != b'\n' {
                    cursor += 1;
                }
                continue;
            }
            _ => {}
        }
        if root.is_some() {
            return Err(ParseError::new(
                TrailingContent,
                start,
                "unexpected content after board document",
            ));
        }
        token_count += 1;
        if token_count > tokens {
            return Err(ParseError::new(
                TokenLimit,
                start,
                format!("board file exceeds the token limit ({tokens})"),
            ));
        }
        let node = if byte == b')' {
            let list = stack.pop().ok_or_else(|| {
                ParseError::new(UnexpectedClose, start, "unexpected closing parenthesis")
            })?;
            SourceNode::List(list.items)
        } else {
            if stack.len() > depth {
                return Err(ParseError::new(
                    DepthLimit,
                    start,
                    format!("S-expression nesting exceeds the depth limit ({depth})"),
                ));
            }
            node_count += 1;
            if node_count > nodes {
                return Err(ParseError::new(
                    NodeLimit,
                    start,
                    format!("board file exceeds the node limit ({nodes})"),
                ));
            }
            if byte == b'(' {
                stack.push(List::default());
                continue;
            }
            let quoted = byte == b'"';
            let value = if quoted {
                read_quoted(input, &mut cursor)?
            } else {
                while cursor < input.len()
                    && !matches!(
                        input[cursor],
                        b' ' | b'\t' | b'\r' | b'\n' | b'(' | b')' | b';'
                    )
                {
                    cursor += 1;
                }
                std::str::from_utf8(&input[start..cursor])
                    .map_err(|_| {
                        ParseError::new(InvalidUtf8, start, "board file contains invalid UTF-8")
                    })?
                    .to_owned()
            };
            if let Some(out) = &mut spans {
                out.push(AtomSpan {
                    start,
                    end: cursor,
                    quoted,
                });
            }
            if let Some((list, parents)) = stack.split_last_mut() {
                let first = list.first_atom.is_none();
                let head = *list.first_atom.get_or_insert(match value.as_str() {
                    "footprint" | "module" => Head::Footprint,
                    "attr" => Head::Attr,
                    _ => Head::Other,
                });
                if quoted {
                    let structural = first
                        && matches!(
                            value.as_str(),
                            "kicad_pcb" | "footprint" | "module" | "uuid"
                        );
                    let attribute = matches!(head, Head::Attr)
                        && matches!(
                            parents.last().and_then(|p| p.first_atom),
                            Some(Head::Footprint)
                        );
                    quoted_filter |= structural || attribute;
                }
            }
            SourceNode::Atom(value)
        };
        if let Some(parent) = stack.last_mut() {
            parent.items.push(node);
        } else {
            root = Some(node);
        }
    }
    if !stack.is_empty() {
        return Err(ParseError::new(
            UnclosedList,
            cursor,
            "unclosed list in board file",
        ));
    }
    let root =
        root.ok_or_else(|| ParseError::new(UnexpectedEnd, cursor, "unexpected end of board file"))?;
    Ok((root, quoted_filter))
}

fn read_quoted(input: &[u8], cursor: &mut usize) -> Result<String, ParseError> {
    use ParseErrorCode::*;
    let start = *cursor - 1;
    let mut output = Vec::new();
    while *cursor < input.len() {
        let at = *cursor;
        match input[*cursor] {
            b'"' => {
                *cursor += 1;
                return String::from_utf8(output).map_err(|_| {
                    ParseError::new(InvalidUtf8, start, "quoted value decodes to invalid UTF-8")
                });
            }
            b'\\' => {
                *cursor += 1;
                let escaped = *input.get(*cursor).ok_or_else(|| {
                    ParseError::new(InvalidEscape, at, "unterminated escape in quoted value")
                })?;
                *cursor += 1;
                match escaped {
                    b'n' => output.push(b'\n'),
                    b'r' => output.push(b'\r'),
                    b't' => output.push(b'\t'),
                    b'"' => output.push(b'"'),
                    b'\\' => output.push(b'\\'),
                    b'x' => {
                        let high =
                            input
                                .get(*cursor)
                                .copied()
                                .and_then(hex_value)
                                .ok_or_else(|| {
                                    ParseError::new(InvalidEscape, at, "invalid hexadecimal escape")
                                })?;
                        let low = input
                            .get(*cursor + 1)
                            .copied()
                            .and_then(hex_value)
                            .ok_or_else(|| {
                                ParseError::new(InvalidEscape, at, "invalid hexadecimal escape")
                            })?;
                        output.push((high << 4) | low);
                        *cursor += 2;
                    }
                    b'0'..=b'7' => {
                        let first = escaped - b'0';
                        let second = input
                            .get(*cursor)
                            .copied()
                            .filter(|value| (b'0'..=b'7').contains(value))
                            .ok_or_else(|| {
                                ParseError::new(InvalidEscape, at, "invalid octal escape")
                            })?
                            - b'0';
                        let third = input
                            .get(*cursor + 1)
                            .copied()
                            .filter(|value| (b'0'..=b'7').contains(value))
                            .ok_or_else(|| {
                                ParseError::new(InvalidEscape, at, "invalid octal escape")
                            })?
                            - b'0';
                        if first > 3 {
                            return Err(ParseError::new(
                                OctalOverflow,
                                at,
                                "octal escape exceeds byte range",
                            ));
                        }
                        output.push((first << 6) | (second << 3) | third);
                        *cursor += 2;
                    }
                    _ => {
                        return Err(ParseError::new(
                            InvalidEscape,
                            at,
                            "unsupported escape in quoted value",
                        ));
                    }
                }
            }
            byte => {
                output.push(byte);
                *cursor += 1;
            }
        }
    }
    Err(ParseError::new(
        UnterminatedString,
        start,
        "unterminated quoted value",
    ))
}

fn hex_value(value: u8) -> Option<u8> {
    match value {
        b'0'..=b'9' => Some(value - b'0'),
        b'a'..=b'f' => Some(value - b'a' + 10),
        b'A'..=b'F' => Some(value - b'A' + 10),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ParseErrorCode::*;

    #[test]
    fn budgets_apply_before_reading_the_next_value() {
        let limits = ParseLimits {
            max_input_bytes: 3,
            max_tokens: 3,
            max_nodes: 2,
            max_depth: 1,
        };
        assert!(parse_document_with_limits(b"(x)", limits).is_ok());
        for (limits, code, offset) in [
            (
                ParseLimits {
                    max_input_bytes: 2,
                    ..limits
                },
                InputLimit,
                2,
            ),
            (
                ParseLimits {
                    max_tokens: 2,
                    ..limits
                },
                TokenLimit,
                2,
            ),
            (
                ParseLimits {
                    max_nodes: 1,
                    ..limits
                },
                NodeLimit,
                1,
            ),
            (
                ParseLimits {
                    max_depth: 0,
                    ..limits
                },
                DepthLimit,
                1,
            ),
        ] {
            let err = parse_document_with_limits(b"(x)", limits).unwrap_err();
            assert_eq!((err.code(), err.byte_offset()), (code, offset));
        }
        // An unfinished string would be a syntax error if scanning continued.
        let err = parse_document_with_limits(
            b"(\"",
            ParseLimits {
                max_nodes: 1,
                ..limits
            },
        )
        .unwrap_err();
        assert_eq!(err.code(), NodeLimit);
    }

    #[test]
    fn requested_depth_cannot_exceed_the_reader_ceiling() {
        let input = "(".repeat(MAX_DEPTH + 2);
        let limits = ParseLimits {
            max_depth: usize::MAX,
            ..Default::default()
        };
        let err = parse_document_with_limits(input.as_bytes(), limits).unwrap_err();
        assert_eq!((err.code(), err.byte_offset()), (DepthLimit, MAX_DEPTH + 1));
    }

    #[test]
    fn trailing_content_stops_before_decoding_another_document() {
        let error = parse_document(br#"(kicad_pcb) "\q""#).unwrap_err();
        assert_eq!((error.code(), error.byte_offset()), (TrailingContent, 12));
    }

    #[test]
    fn octal_escapes_must_fit_and_form_utf8() {
        let valid = parse_document(br#""\303\251\000""#).unwrap();
        assert_eq!(valid.atom(), Some("é\0"));
        assert_eq!(
            parse_document(br#""\377""#).unwrap_err().code(),
            InvalidUtf8
        );
        for src in [br#""\400""#, br#""\777""#] {
            let err = parse_document(src).unwrap_err();
            assert_eq!((err.code(), err.byte_offset()), (OctalOverflow, 1));
        }
        assert_eq!(
            parse_document(br#""\38""#).unwrap_err().code(),
            InvalidEscape
        );
    }

    #[test]
    fn syntax_errors_survive_engine_conversion() {
        use std::error::Error;
        let err: crate::io::EngineError = parse_document(b"\xef\xbb\xbf; comment\n)")
            .unwrap_err()
            .into();
        assert_eq!(err.to_string(), "unexpected closing parenthesis");
        let cause = err.source().unwrap().downcast_ref::<ParseError>().unwrap();
        assert_eq!((cause.code(), cause.byte_offset()), (UnexpectedClose, 13));
        assert!(crate::io::EngineError::new("other").source().is_none());
    }

    #[test]
    fn spans_preserve_lexical_form_in_source_order() {
        let input = br#"(foo (bar "foo") "\146oo")"#;
        let (doc, spans) = parse_document_with_atom_spans(input, Default::default()).unwrap();
        assert_eq!(doc.value_at(2), Some("foo"));
        let forms: Vec<_> = spans
            .iter()
            .map(|s| (&input[s.start..s.end], s.quoted))
            .collect();
        assert_eq!(
            forms,
            vec![
                (&b"foo"[..], false),
                (b"bar", false),
                (br#""foo""#, true),
                (br#""\146oo""#, true)
            ]
        );
    }

    #[test]
    fn quoted_attributes_are_scoped_to_their_parent() {
        for input in [
            r#"(footprint (attr "smd"))"#,
            r#"(module ("attr" smd))"#,
            r#"(kicad_pcb ("footprint" a))"#,
            r#"(footprint ("uuid" a))"#,
        ] {
            assert!(
                parse_document_with_lexical_evidence(input.as_bytes())
                    .unwrap()
                    .1
            );
        }
        assert!(
            !parse_document_with_lexical_evidence(
                br#"(kicad_pcb (footprint "attr" (attr smd)) (attr "smd"))"#
            )
            .unwrap()
            .1
        );
    }
}
