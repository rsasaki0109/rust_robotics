//! YAML with the place of everything in it, so that mistakes can be shown and put right
//! without touching the rest of the file.

use std::collections::HashMap;
use std::ops::Range;

use yaml_rust2::parser::{Event, Parser};
use yaml_rust2::scanner::{Marker, TScalarStyle};

const DEEPEST: usize = 64;

/// Where something is written.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub(super) struct Place {
    /// From 1.
    pub line: usize,
    /// In the text. Empty if it is written in a way that is not simply replaced.
    pub at: Range<usize>,
}

#[derive(Debug, Clone, PartialEq)]
pub(super) struct Word {
    pub text: String,
    pub place: Place,
}

#[derive(Debug, Clone, PartialEq)]
pub(super) struct Node {
    pub place: Place,
    pub value: Content,
}

#[derive(Debug, Clone, PartialEq)]
pub(super) enum Content {
    Map(Vec<(Word, Node)>),
    List(Vec<Node>),
    /// And whether it is without quotes.
    Scalar(String, bool),
}

/// What a value is for ROS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Kind {
    Nothing,
    Bool,
    Integer,
    Double,
    Text,
    List,
    Map,
}

impl Node {
    pub fn map(&self) -> &[(Word, Node)] {
        match &self.value {
            Content::Map(all) => all,
            _ => &[],
        }
    }

    pub fn is_map(&self) -> bool {
        matches!(self.value, Content::Map(_))
    }

    pub fn entry(&self, name: &str) -> Option<(&Word, &Node)> {
        // The last one counts, as in Python.
        let found = self.map().iter().rev().find(|(key, _)| key.text == name);
        found.map(|(key, value)| (key, value))
    }

    pub fn get(&self, name: &str) -> Option<&Node> {
        self.entry(name).map(|(_, value)| value)
    }

    pub fn text(&self) -> Option<&str> {
        match &self.value {
            Content::Scalar(text, _) => Some(text),
            _ => None,
        }
    }

    pub fn list(&self) -> &[Node] {
        match &self.value {
            Content::List(all) => all,
            _ => &[],
        }
    }

    /// The items of a list that are words.
    pub fn words(&self) -> Vec<Word> {
        let word = |node: &Node| {
            Some(Word {
                text: node.text()?.to_owned(),
                place: node.place.clone(),
            })
        };
        self.list().iter().filter_map(word).collect()
    }

    pub fn is(&self, value: bool) -> bool {
        self.kind() == Kind::Bool && self.text().is_some_and(|text| yes(text) == Some(value))
    }

    pub fn number(&self) -> Option<f64> {
        match self.kind() {
            Kind::Integer | Kind::Double => number(self.text()?),
            _ => None,
        }
    }

    pub fn kind(&self) -> Kind {
        match &self.value {
            Content::Map(_) => Kind::Map,
            Content::List(_) => Kind::List,
            Content::Scalar(_, false) => Kind::Text,
            Content::Scalar(text, true) => kind(text),
        }
    }
}

fn yes(text: &str) -> Option<bool> {
    match &text.to_ascii_lowercase()[..] {
        "true" | "yes" | "on" => Some(true),
        "false" | "no" | "off" => Some(false),
        _ => None,
    }
}

pub(super) fn number(text: &str) -> Option<f64> {
    let digits = text.trim_start_matches(['+', '-']);
    let special = [".inf", ".nan"]
        .iter()
        .any(|s| digits.eq_ignore_ascii_case(s));
    if special {
        return Some(f64::INFINITY);
    }
    let first = digits.chars().next()?;
    if !first.is_ascii_digit() && first != '.' {
        return None;
    }
    text.replace('_', "").parse().ok()
}

/// What a value without quotes is.
pub(super) fn kind(text: &str) -> Kind {
    if text.is_empty() || text == "~" || text.eq_ignore_ascii_case("null") {
        return Kind::Nothing;
    }
    if yes(text).is_some() {
        return Kind::Bool;
    }
    let digits = text.trim_start_matches(['+', '-']);
    let hex = digits.strip_prefix("0x");
    let hex = hex.is_some_and(|h| !h.is_empty() && h.chars().all(|c| c.is_ascii_hexdigit()));
    let whole = |c: char| c.is_ascii_digit() || c == '_';
    if hex || digits.starts_with(|c: char| c.is_ascii_digit()) && digits.chars().all(whole) {
        return Kind::Integer;
    }
    match number(text) {
        Some(_) => Kind::Double,
        None => Kind::Text,
    }
}

/// What is wrong with the text, and in which line.
pub(super) fn parse(text: &str) -> Result<Node, (usize, String)> {
    let mut reader = Reader {
        parser: Parser::new_from_str(text),
        text,
        // Its places count letters.
        bytes: (!text.is_ascii()).then(|| text.char_indices().map(|(k, _)| k).collect()),
        anchors: HashMap::new(),
        depth: 0,
    };
    loop {
        match reader.next()? {
            (Event::StreamEnd, at) => {
                return Ok(Node {
                    place: reader.place(&at, ""),
                    value: Content::Scalar(String::new(), true),
                })
            }
            (Event::StreamStart | Event::DocumentStart, _) => {}
            (event, at) => return reader.node(event, at),
        }
    }
}

struct Reader<'a> {
    parser: Parser<std::str::Chars<'a>>,
    text: &'a str,
    bytes: Option<Vec<usize>>,
    anchors: HashMap<usize, Node>,
    depth: usize,
}

impl Reader<'_> {
    fn next(&mut self) -> Result<(Event, Marker), (usize, String)> {
        let next = self.parser.next_token();
        next.map_err(|e| (e.marker().line().max(1), e.info().to_string()))
    }

    fn place(&self, at: &Marker, text: &str) -> Place {
        let start = match &self.bytes {
            Some(bytes) => bytes.get(at.index()).copied().unwrap_or(self.text.len()),
            None => at.index().min(self.text.len()),
        };
        let rest = &self.text[start..];
        let quoted = ['"', '\''].iter().any(|&q| {
            let inside = rest.strip_prefix(q).and_then(|r| r.strip_prefix(text));
            inside.is_some_and(|r| r.starts_with(q))
        });
        let length = match () {
            () if text.is_empty() => 0,
            () if quoted => text.len() + 2,
            () if rest.starts_with(text) => text.len(),
            () => 0,
        };
        Place {
            line: at.line(),
            at: start..start + length,
        }
    }

    fn node(&mut self, event: Event, at: Marker) -> Result<Node, (usize, String)> {
        let place = self.place(&at, "");
        self.depth += 1;
        if self.depth > DEEPEST {
            return Err((place.line, "too many lists in each other".into()));
        }
        let (node, anchor) = match event {
            Event::Scalar(text, style, anchor, _) => {
                let place = self.place(&at, &text);
                let value = Content::Scalar(text, style == TScalarStyle::Plain);
                (Node { place, value }, anchor)
            }
            Event::SequenceStart(anchor, _) => {
                let mut items = Vec::new();
                loop {
                    match self.next()? {
                        (Event::SequenceEnd, _) => break,
                        (event, at) => items.push(self.node(event, at)?),
                    }
                }
                let value = Content::List(items);
                (Node { place, value }, anchor)
            }
            Event::MappingStart(anchor, _) => {
                let mut items: Vec<(Word, Node)> = Vec::new();
                loop {
                    let key = match self.next()? {
                        (Event::MappingEnd, _) => break,
                        (event, at) => self.node(event, at)?,
                    };
                    let (event, at) = self.next()?;
                    let value = self.node(event, at)?;
                    let Content::Scalar(text, _) = key.value else {
                        continue;
                    };
                    if text == "<<" {
                        // Those that are merged only count where there is none.
                        let all = match &value.value {
                            Content::List(all) => all.iter().flat_map(Node::map).cloned().collect(),
                            _ => value.map().to_vec(),
                        };
                        items.splice(0..0, all);
                        continue;
                    }
                    let place = key.place;
                    items.push((Word { text, place }, value));
                }
                let value = Content::Map(items);
                (Node { place, value }, anchor)
            }
            Event::Alias(anchor) => {
                let unknown = || (place.line, "it refers to something not there".to_string());
                (self.anchors.get(&anchor).cloned().ok_or_else(unknown)?, 0)
            }
            _ => return Err((place.line, "it ends too early".into())),
        };
        if anchor > 0 {
            self.anchors.insert(anchor, node.clone());
        }
        self.depth -= 1;
        Ok(node)
    }
}
