// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Document, Kind, Limit, Limits, Node, ReadError, Record};
use alloc::vec::Vec;
use arbeto::{CollectInto, Grammar, ParseLimits, ReduceError, SyntaxEvent};
use core::ops::Range;

#[expect(
    unreachable_pub,
    clippy::allow_attributes,
    reason = "Arbeto emits a public module with allowances for unused entry points"
)]
mod record {
    include!(concat!(env!("OUT_DIR"), "/record.rs"));
}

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
            .visit(rule, &source[span.clone()], span.start, |event| {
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
    let mut records = record::Parser::default();
    loop {
        if doc.records.len() < limits.entities
            && let Some(span) = input.record_prefix(&mut records, &mut builder.items)?
        {
            builder.append(&mut doc, limits.values, span)?;
            continue;
        }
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
        // A generated mismatch can point into a discarded alternative.
        // Recover the grammar diagnostic on this cold path only.
        return Err(match parser.parse("record", text, span.start) {
            Err(err) => syntax(err),
            Ok(_) => ReadError::Syntax { span },
        });
    }
    let span = input.required()?;
    parser
        .parse("exchange-end", &source[span.clone()], span.start)
        .map_err(syntax)?;
    if let Some(span) = input.next()? {
        return Err(ReadError::Syntax { span });
    }

    // Already ordered files need no permutation. Equal numbers must
    // still reach the duplicate check below.
    if doc
        .records
        .windows(2)
        .all(|pair| pair[0].number < pair[1].number)
    {
        return Ok(doc);
    }
    doc.by_number = (0..compact(doc.records.len())).collect();
    doc.by_number
        .sort_unstable_by_key(|&i| (doc.records[i as usize].number, i));
    for pair in doc.by_number.windows(2) {
        let a = &doc.records[pair[0] as usize];
        let b = &doc.records[pair[1] as usize];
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

// The generated parser can backtrack during a reduction. Collect only
// semantic items in reusable statement scratch until the record matches.
struct Item {
    // The first item is the definition ID, which has no value kind.
    kind: Option<Kind>,
    span: Range<u32>,
}

fn item(m: arbeto::Reduction<'_, '_>) -> Option<Item> {
    let kind = match m.rule {
        "id" => None,
        "typed" => Some(Kind::Typed),
        "list" => Some(Kind::List),
        "reference" => Some(Kind::Reference),
        "number" => Some(Kind::Number),
        "string" => Some(Kind::String),
        "enumeration" => Some(Kind::Enumeration),
        "omitted" => Some(Kind::Omitted),
        "derived" => Some(Kind::Derived),
        _ => return None,
    };
    Some(Item {
        kind,
        span: compact(m.span.start)..compact(m.span.end),
    })
}

#[derive(Default)]
struct Builder {
    items: Vec<Item>,
    pending: Vec<u32>,
}

impl Builder {
    fn collect(&mut self, doc: &mut Document<'_>, at: usize) -> Range<u32> {
        let start = compact(doc.children.len());
        doc.children.extend_from_slice(&self.pending[at..]);
        self.pending.truncate(at);
        start..compact(doc.children.len())
    }

    fn append(
        &mut self,
        doc: &mut Document<'_>,
        max: u32,
        span: Range<usize>,
    ) -> Result<(), ReadError> {
        let start = compact(doc.nodes.len());
        let mut id = None;
        for i in 0..self.items.len() {
            let item = &self.items[i];
            let range = item.span.start as usize..item.span.end as usize;
            let Some(kind) = item.kind else {
                id = Some(number(&doc.source[range.clone()], range)?);
                continue;
            };
            if kind == Kind::Reference {
                number(&doc.source[range.clone()], range.clone())?;
            }
            if doc.nodes.len() >= max as usize {
                return Err(ReadError::Limit {
                    limit: Limit::Values,
                    offset: range.start,
                });
            }
            let span = item.span.clone();
            // Postorder leaves an aggregate's immediate children at the
            // end of the pending list, after any earlier siblings.
            let before = doc.children.len();
            if matches!(kind, Kind::Typed | Kind::List) {
                let mut at = self.pending.len();
                while at > 0 && doc.nodes[self.pending[at - 1] as usize].span.start > span.start {
                    at -= 1;
                }
                self.collect(doc, at);
            }
            self.pending.push(compact(doc.nodes.len()));
            doc.nodes.push(Node {
                kind,
                span,
                children_end: compact(doc.children.len()),
                has_children: before != doc.children.len(),
            });
        }
        let components = self.collect(doc, 0);
        doc.records.push(Record {
            number: id.expect("a matched record has a definition ID"),
            span: compact(span.start)..compact(span.end),
            components,
            nodes: start..compact(doc.nodes.len()),
        });
        Ok(())
    }
}

// Bound each match before giving it to Arbeto.
struct Statements<'a> {
    source: &'a str,
    at: usize,
    limits: &'a Limits,
}
impl Statements<'_> {
    // Bound the slice including leading trivia. The generated parser counts
    // groups as it consumes them, so even a long record needs only one pass.
    fn record_prefix(
        &mut self,
        parser: &mut record::Parser,
        items: &mut Vec<Item>,
    ) -> Result<Option<Range<usize>>, ReadError> {
        let end = self
            .source
            .floor_char_boundary(self.at.saturating_add(self.limits.statement_bytes));
        let mut rest = &self.source[self.at..end];
        let limits = ParseLimits::default().with_nesting(self.limits.depth);
        items.clear();
        let mut out = CollectInto::new(items, item);
        match parser.reduce_prefix_with_limits(&mut rest, self.at, &mut out, limits) {
            Ok(_) => {
                self.at = end - rest.len();
                // The first reduction is the definition ID, after leading trivia.
                Ok(Some(items[0].span.start as usize..self.at))
            }
            Err(ReduceError::NestingLimit { offset }) => Err(ReadError::Limit {
                limit: Limit::Depth,
                offset,
            }),
            // Scan the section end, a truncated statement or an invalid
            // record with the same bounds as the exchange envelope.
            Err(ReduceError::NoMatch { .. }) => Ok(None),
            // Do not retry a work limit in the interpreter.
            Err(_) => Err(ReadError::Syntax {
                span: self.required()?,
            }),
        }
    }

    fn required(&mut self) -> Result<Range<usize>, ReadError> {
        self.next()?.ok_or(ReadError::Syntax {
            span: self.at..self.at,
        })
    }

    fn next(&mut self) -> Result<Option<Range<usize>>, ReadError> {
        let limit = self.at.saturating_add(self.limits.statement_bytes);
        // Bound the entire scan, including lookahead, before entering the loop.
        // The byte limit can split a UTF-8 code point. Only take string slices
        // at the ASCII delimiters of a complete statement.
        let bytes = &self.source.as_bytes()[..self.source.len().min(limit)];
        let mut depth = 0_usize;
        let mut start = self.at;
        let mut at = start;
        while at < bytes.len() {
            let i = at;
            let b = bytes[i];
            at += 1;
            match b {
                b';' => {
                    self.at = at;
                    return Ok(Some(start..at));
                }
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
                b'\'' => {
                    // A doubled quote closes and immediately reopens the run.
                    let Some(end) = bytes[at..].iter().position(|&c| c == b'\'') else {
                        break;
                    };
                    at += end + 1;
                }
                b'/' if bytes.get(at) == Some(&b'*') => {
                    let body = at + 1;
                    let Some(end) = bytes[body..].windows(2).position(|w| w == b"*/") else {
                        start = i;
                        break;
                    };
                    at = body + end + 2;
                    if start == i {
                        start = at;
                    }
                }
                _ if start == i && b.is_ascii_whitespace() => start = at,
                _ => {}
            }
        }
        if limit < self.source.len() {
            return Err(ReadError::Limit {
                limit: Limit::StatementBytes,
                offset: limit,
            });
        }
        self.at = bytes.len();
        if start < self.at {
            return Err(ReadError::Syntax {
                span: start..self.at,
            });
        }
        Ok(None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generated_prefix_stops_at_the_excess_opener_and_can_retry() {
        let source = " /* β */ #1=A(B((1))); #2=C();";
        let mut limits = Limits {
            depth: 2,
            ..Limits::default()
        };
        let mut parser = record::Parser::default();
        let mut items = Vec::new();
        let mut input = Statements {
            source,
            at: source.find('#').unwrap(),
            limits: &limits,
        };
        let start = input.at;
        assert_eq!(
            input.record_prefix(&mut parser, &mut items),
            Err(ReadError::Limit {
                limit: Limit::Depth,
                offset: source.find("(1)").unwrap(),
            })
        );
        assert_eq!(input.at, start);
        assert!(items.is_empty());
        limits.depth = 3;
        let mut input = Statements {
            source,
            at: start,
            limits: &limits,
        };
        let span = input
            .record_prefix(&mut parser, &mut items)
            .unwrap()
            .unwrap();
        assert_eq!(&source[span], "#1=A(B((1)));");
        assert_eq!(&source[input.at..], " #2=C();");
    }

    #[test]
    fn generated_prefix_counts_open_groups_instead_of_bytes_or_siblings() {
        let mut parser = record::Parser::default();
        let mut items = Vec::new();
        for source in [
            " /* ( */ #1=A('β;((''x',(),(),(),B());",
            " #2=(A() B() /* ( */ C());",
        ] {
            let limits = Limits {
                depth: 2,
                statement_bytes: source.len(),
                ..Limits::default()
            };
            let mut input = Statements {
                source,
                at: 0,
                limits: &limits,
            };
            assert_eq!(
                input.record_prefix(&mut parser, &mut items),
                Ok(Some(source.find('#').unwrap()..source.len()))
            );
        }
    }

    #[test]
    fn statement_limits_include_trivia_and_can_split_utf8_or_a_delimiter() {
        let source = " /*;*/ #1=A('β;''x',/* ) */());";
        let scan = |statement_bytes| {
            let limits = Limits {
                statement_bytes,
                ..Limits::default()
            };
            Statements {
                source,
                at: 0,
                limits: &limits,
            }
            .next()
        };
        for offset in 0..source.len() {
            assert_eq!(
                scan(offset),
                Err(ReadError::Limit {
                    limit: Limit::StatementBytes,
                    offset
                })
            );
        }
        assert_eq!(scan(source.len()), Ok(Some(7..source.len())));
    }
}
