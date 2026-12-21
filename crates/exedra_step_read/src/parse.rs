// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Document, Kind, Limit, Limits, Node, ReadError, Record};
use alloc::vec::Vec;
use arbeto::{Grammar, SyntaxElement, SyntaxEvent};
use core::ops::Range;

// The file size and number of nodes are checked before storing offsets.
// Each child slot belongs to exactly one indexed node.
fn compact(n: usize) -> u32 {
    u32::try_from(n).expect("bounded by file size or node count")
}

fn number(token: &str, span: Range<usize>) -> Result<u64, ReadError> {
    token[1..]
        .parse()
        .map_err(|_| ReadError::NumberOverflow { span })
}

pub(super) fn document<'s>(source: &'s str, limits: &Limits) -> Result<Document<'s>, ReadError> {
    let max = limits.bytes.min(u32::MAX as usize);
    if source.len() > max {
        return Err(ReadError::Limit {
            limit: Limit::Bytes,
            offset: max,
        });
    }
    let grammar = Grammar::compile(include_str!("part21.arbeto")).expect("tested STEP grammar");
    let mut parser = grammar.parser();
    let mut doc = Document {
        source,
        schemas: Vec::new(),
        records: Vec::new(),
        by_number: Vec::new(),
        nodes: Vec::new(),
        children: Vec::new(),
    };
    let mut input = Statements {
        source,
        at: 0,
        limits,
    };
    for rule in [
        "exchange",
        "header",
        "description",
        "filename",
        "schemas",
        "section-end",
        "data",
    ] {
        let span = input.required()?;
        parser
            .visit_lossless(rule, &source[span.clone()], span.start, |event| {
                if rule == "schemas"
                    && let SyntaxEvent::Token(e) = event
                    && e.kind.name() == Some("string")
                {
                    doc.schemas.push(&source[e.span.start + 1..e.span.end - 1]);
                }
            })
            .map_err(syntax)?;
    }
    let mut builder = Builder::default();
    loop {
        let span = input.required()?;
        let text = &source[span.clone()];
        if !text.starts_with('#') {
            parser
                .parse("section-end", text, span.start)
                .map_err(syntax)?;
            break;
        }
        if doc.records.len() >= limits.entities {
            return Err(ReadError::Limit {
                limit: Limit::Entities,
                offset: span.start,
            });
        }
        let start = compact(doc.nodes.len());
        let mut result = Ok(());
        parser
            .visit_lossless("record", text, span.start, |event| {
                if result.is_ok() {
                    result = builder.event(event, &mut doc, limits.values);
                }
            })
            .map_err(syntax)?;
        result?;
        let components = builder.collect(&mut doc, 0);
        doc.records.push(Record {
            number: builder.number,
            span: compact(span.start)..compact(span.end),
            components,
            nodes: start..compact(doc.nodes.len()),
        });
    }
    let span = input.required()?;
    parser
        .parse("exchange-end", &source[span.clone()], span.start)
        .map_err(syntax)?;
    if let Some(span) = input.next()? {
        return Err(ReadError::Syntax { span });
    }

    doc.by_number = (0..doc.records.len()).collect();
    doc.by_number
        .sort_unstable_by_key(|&i| (doc.records[i].number, i));
    for pair in doc.by_number.windows(2) {
        let a = &doc.records[pair[0]];
        let b = &doc.records[pair[1]];
        if a.number == b.number {
            return Err(ReadError::Duplicate {
                number: a.number,
                first: a.span.start as usize,
                second: b.span.start as usize,
            });
        }
    }
    Ok(doc)
}

fn syntax(error: arbeto::ParseError<'_>) -> ReadError {
    ReadError::Syntax {
        span: error.span.start..error.span.end,
    }
}

// Flush immediate child IDs together as each aggregate closes. Children
// of a nested aggregate have already been drained from the pending stack.
#[derive(Default)]
struct Builder {
    number: u64,
    frames: Vec<Option<(Node, usize)>>,
    pending: Vec<u32>,
}

impl Builder {
    fn collect(&mut self, doc: &mut Document<'_>, at: usize) -> Range<u32> {
        let start = compact(doc.children.len());
        doc.children.extend_from_slice(&self.pending[at..]);
        self.pending.truncate(at);
        start..compact(doc.children.len())
    }

    fn event(
        &mut self,
        event: SyntaxEvent<'_, '_>,
        doc: &mut Document<'_>,
        max: u32,
    ) -> Result<(), ReadError> {
        match event {
            SyntaxEvent::Start(e) => {
                let node = self.node(e)?;
                self.frames.push(node.map(|n| (n, self.pending.len())));
            }
            SyntaxEvent::Token(e) => {
                if let Some(n) = self.node(e)? {
                    self.push(doc, n, max)?;
                }
            }
            SyntaxEvent::Finish => {
                if let Some((mut n, at)) = self.frames.pop().expect("balanced grammar events") {
                    n.children = self.collect(doc, at);
                    self.push(doc, n, max)?;
                }
            }
        }
        Ok(())
    }

    fn push(&mut self, doc: &mut Document<'_>, node: Node, max: u32) -> Result<(), ReadError> {
        if doc.nodes.len() >= max as usize {
            return Err(ReadError::Limit {
                limit: Limit::Values,
                offset: node.span.start as usize,
            });
        }
        self.pending.push(compact(doc.nodes.len()));
        doc.nodes.push(node);
        Ok(())
    }

    fn node(&mut self, e: SyntaxElement<'_, '_>) -> Result<Option<Node>, ReadError> {
        let span = e.span.start..e.span.end;
        let kind = match e.kind.name() {
            Some("id") => {
                self.number = number(e.text, span)?;
                return Ok(None);
            }
            Some("typed") => Kind::Typed,
            Some("list") => Kind::List,
            Some("reference") => {
                number(e.text, span.clone())?;
                Kind::Reference
            }
            Some("number") => Kind::Number,
            Some("string") => Kind::String,
            Some("enumeration") => Kind::Enumeration,
            Some("omitted") => Kind::Omitted,
            Some("derived") => Kind::Derived,
            _ => return Ok(None),
        };
        Ok(Some(Node {
            kind,
            span: compact(span.start)..compact(span.end),
            children: 0..0,
        }))
    }
}

// Bound each match before giving it to Arbeto. Quoted semicolons and comment
// delimiters can occur in product names. A doubled quote closes and immediately
// reopens the quoted run, leaving the framing state unchanged.
struct Statements<'a> {
    source: &'a str,
    at: usize,
    limits: &'a Limits,
}
impl Statements<'_> {
    fn required(&mut self) -> Result<Range<usize>, ReadError> {
        self.next()?.ok_or(ReadError::Syntax {
            span: self.at..self.at,
        })
    }

    fn next(&mut self) -> Result<Option<Range<usize>>, ReadError> {
        let bytes = self.source.as_bytes();
        let limit = self.at.saturating_add(self.limits.statement_bytes);
        let mut start = None;
        let mut quoted = false;
        let mut comment = None;
        let mut depth = 0_usize;
        while self.at < bytes.len() {
            let i = self.at;
            if i >= limit {
                return Err(ReadError::Limit {
                    limit: Limit::StatementBytes,
                    offset: limit,
                });
            }
            let b = bytes[i];
            self.at += 1;
            if comment.is_some() {
                if b == b'*' && bytes.get(self.at) == Some(&b'/') {
                    self.at += 1;
                    if self.at > limit {
                        return Err(ReadError::Limit {
                            limit: Limit::StatementBytes,
                            offset: limit,
                        });
                    }
                    comment = None;
                }
                continue;
            }
            if quoted {
                if b == b'\'' {
                    quoted = false;
                }
                continue;
            }
            if b == b'/' && bytes.get(self.at) == Some(&b'*') {
                comment = Some(i);
                self.at += 1;
                continue;
            }
            if b.is_ascii_whitespace() {
                continue;
            }
            let first = *start.get_or_insert(i);
            match b {
                b'\'' => quoted = true,
                b';' => return Ok(Some(first..self.at)),
                b'(' => {
                    depth += 1;
                    if depth > self.limits.depth {
                        return Err(ReadError::Limit {
                            limit: Limit::Depth,
                            offset: i,
                        });
                    }
                }
                b')' => depth = depth.saturating_sub(1),
                _ => {}
            }
        }
        if let Some(i) = comment.or(start) {
            return Err(ReadError::Syntax { span: i..self.at });
        }
        Ok(None)
    }
}
