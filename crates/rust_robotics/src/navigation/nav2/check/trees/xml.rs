//! As much of XML as behavior trees need, with the places of all names and values.
//! It takes what tinyxml2, with which Nav2 reads them, takes.

use std::ops::Range;

/// A part of the text, and what it stands for.
#[derive(Debug, Clone)]
pub(super) struct Word {
    pub(super) text: String,
    pub(super) at: Range<usize>,
}

#[derive(Debug, Clone)]
pub(super) struct Attribute {
    pub(super) name: Word,
    pub(super) value: Word,
    /// In the file, from 1.
    pub(super) line: usize,
}

#[derive(Debug, Clone)]
pub(super) struct Element {
    pub(super) name: Word,
    /// The name where it is closed, unless it is closed at once.
    pub(super) closing: Option<Range<usize>>,
    pub(super) attributes: Vec<Attribute>,
    pub(super) children: Vec<Element>,
    pub(super) line: usize,
}

impl Element {
    pub(super) fn get(&self, name: &str) -> Option<&Attribute> {
        self.attributes.iter().find(|a| a.name.text == name)
    }

    pub(super) fn value(&self, name: &str) -> Option<&str> {
        self.get(name).map(|a| &a.value.text[..])
    }

    /// Where another attribute can go in.
    pub(super) fn end(&self) -> usize {
        self.attributes
            .last()
            .map_or(self.name.at.end, |a| a.value.at.end + 1)
    }
}

/// Where it cannot be read, and why.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct Unreadable {
    pub(super) line: usize,
    pub(super) what: String,
}

struct Reader<'a> {
    text: &'a str,
    at: usize,
    /// Where lines begin.
    lines: Vec<usize>,
}

/// More than any tree has, and few enough for the stack.
const DEEPEST: usize = 200;

/// The first element. What comes after it is of no interest, as for Nav2.
pub(super) fn read(text: &str) -> Result<Element, Unreadable> {
    let lines = std::iter::once(0).chain(text.match_indices('\n').map(|(at, _)| at + 1));
    let mut reader = Reader {
        text,
        at: 0,
        lines: lines.collect(),
    };
    if text.starts_with('\u{feff}') {
        reader.at = 3;
    }
    loop {
        reader.blank();
        if reader.rest().is_empty() {
            return Err(reader.wrong("there is nothing in it"));
        }
        if reader.aside()? {
            continue;
        }
        if !reader.rest().starts_with('<') {
            return Err(reader.wrong("this is no XML"));
        }
        return reader.element(0);
    }
}

impl<'a> Reader<'a> {
    fn rest(&self) -> &'a str {
        &self.text[self.at..]
    }

    fn line(&self, at: usize) -> usize {
        self.lines.partition_point(|&start| start <= at)
    }

    fn wrong(&self, what: impl Into<String>) -> Unreadable {
        Unreadable {
            line: self.line(self.at),
            what: what.into(),
        }
    }

    fn blank(&mut self) {
        let rest = self.rest();
        self.at += rest.len() - rest.trim_start().len();
    }

    fn take(&mut self, start: &str) -> bool {
        let found = self.rest().starts_with(start);
        self.at += if found { start.len() } else { 0 };
        found
    }

    /// Up to this and past it.
    fn past(&mut self, end: &str, of: &str) -> Result<&'a str, Unreadable> {
        let rest = self.rest();
        let Some(at) = rest.find(end) else {
            return Err(self.wrong(format!("{of} does not end")));
        };
        self.at += at + end.len();
        Ok(&rest[..at])
    }

    /// Comments and the like.
    fn aside(&mut self) -> Result<bool, Unreadable> {
        for (start, end, of) in [
            ("<!--", "-->", "this comment"),
            ("<![CDATA[", "]]>", "this text"),
            ("<?", "?>", "this declaration"),
            ("<!", ">", "this declaration"),
        ] {
            if self.rest().starts_with(start) {
                self.at += start.len();
                self.past(end, of)?;
                return Ok(true);
            }
        }
        Ok(false)
    }

    fn name(&mut self) -> Option<Word> {
        let rest = self.rest();
        let first = |c: char| c.is_alphabetic() || c == '_' || c == ':' || !c.is_ascii();
        let part = |c: char| first(c) || c.is_ascii_digit() || c == '.' || c == '-';
        if !rest.starts_with(first) {
            return None;
        }
        let length = rest.find(|c| !part(c)).unwrap_or(rest.len());
        let at = self.at..self.at + length;
        self.at = at.end;
        let text = rest[..length].to_string();
        Some(Word { text, at })
    }

    fn element(&mut self, depth: usize) -> Result<Element, Unreadable> {
        let line = self.line(self.at);
        self.take("<");
        let Some(name) = self.name() else {
            return Err(self.wrong("after < there has to be a name; as a sign it is written &lt;"));
        };
        let mut element = Element {
            closing: None,
            attributes: Vec::new(),
            children: Vec::new(),
            line,
            name,
        };
        let called = element.name.text.clone();
        if depth > DEEPEST {
            return Err(self.wrong("too many of them in one another"));
        }
        loop {
            self.blank();
            if self.take("/>") {
                return Ok(element);
            }
            if self.take(">") {
                break;
            }
            let line = self.line(self.at);
            let Some(name) = self.name() else {
                return Err(self.wrong(format!("<{called}> does not end as it should")));
            };
            self.blank();
            let equal = self.take("=");
            self.blank();
            let quote = self.rest().chars().next().filter(|c| "\"'".contains(*c));
            let (true, Some(quote)) = (equal, quote) else {
                let what = format!("{} has to have a value in quotation marks", name.text);
                return Err(self.wrong(what));
            };
            self.at += 1;
            let start = self.at;
            let raw = self.past(quote.encode_utf8(&mut [0; 4]), &name.text)?;
            if element.get(&name.text).is_some() {
                let what = format!("<{called}> has {} twice", name.text);
                return Err(Unreadable { line, what });
            }
            element.attributes.push(Attribute {
                name,
                value: Word {
                    text: meant(raw),
                    at: start..start + raw.len(),
                },
                line,
            });
        }
        loop {
            // Text between them is nothing to Nav2.
            let Some(next) = self.rest().find('<') else {
                let what = format!("<{called}> is not closed");
                return Err(Unreadable { line, what });
            };
            self.at += next;
            if self.aside()? {
                continue;
            }
            if self.take("</") {
                let end = self.name();
                // Nav2 does not mind if there is something else in it.
                let closed = !self.rest().starts_with("<") && self.past(">", "this tag").is_ok();
                return match end.filter(|_| closed) {
                    Some(end) if end.text == called => {
                        element.closing = Some(end.at);
                        Ok(element)
                    }
                    Some(end) => {
                        let from = match line == self.line(self.at) {
                            true => String::new(),
                            false => format!(" of line {line}"),
                        };
                        Err(self.wrong(format!("</{}> where <{called}>{from} is open", end.text)))
                    }
                    None => Err(self.wrong(format!("</{called}> does not end as it should"))),
                };
            }
            element.children.push(self.element(depth + 1)?);
        }
    }
}

fn meant(raw: &str) -> String {
    if !raw.contains('&') {
        return raw.to_string();
    }
    let mut text = raw.to_string();
    for (from, to) in [
        ("&lt;", "<"),
        ("&gt;", ">"),
        ("&quot;", "\""),
        ("&apos;", "'"),
        ("&#10;", "\n"),
        ("&amp;", "&"),
    ] {
        text = text.replace(from, to);
    }
    text
}

/// As it is written in a value.
pub(super) fn written(text: &str) -> String {
    text.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_what_nav2_reads() {
        let text = "\u{feff}<?xml version=\"1.0\"?>\n<!-- a -- b -->\n<root a='1'>\n  text <B b = \"x &amp; &lt;\"c=\"2\"\n d=\"3\"/><![CDATA[ < ]]>\n</root><more/>";
        let root = read(text).unwrap();
        assert_eq!((&root.name.text[..], root.line), ("root", 3));
        assert_eq!(root.value("a"), Some("1"));
        assert_eq!(&text[root.closing.clone().unwrap()], "root");
        let b = &root.children[0];
        assert_eq!(b.value("b"), Some("x & <"));
        assert_eq!(b.get("d").unwrap().line, 5);
        assert_eq!(&text[b.end()..b.end() + 2], "/>");
        assert_eq!(written("a & \"b\""), "a &amp; &quot;b&quot;");
    }

    #[test]
    fn says_where_it_ends() {
        for (text, line, what) in [
            ("", 1, "nothing"),
            ("a: 1", 1, "no XML"),
            ("<a>\n<b>\n</a>", 3, "</a> where <b> of line 2"),
            ("<a>\n<b/>", 1, "not closed"),
            ("<a>\n<b c=1/></a>", 2, "quotation"),
            ("<a>\n<b c='1' c='2'/></a>", 2, "twice"),
            ("<a>\n<b c='1/></a>", 2, "does not end"),
            ("<a>\n<!-- </a>", 2, "comment"),
            ("<a>1 < 2</a>", 1, "&lt;"),
        ] {
            let found = read(text).unwrap_err();
            assert_eq!(found.line, line, "{text}");
            assert!(found.what.contains(what), "{text}: {}", found.what);
        }
        assert!(read(&"<a>".repeat(100_000)).is_err());
    }
}
