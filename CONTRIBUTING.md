# Contributing to ROBOTICS-for-PEOPLE

Welcome to the ROBOTICS-for-PEOPLE open-source textbook project! I'm excited that you're interested in contributing. This guide will help you get started.

## Purpose

The goal of ROBOTICS-for-PEOPLE is to create a comprehensive, accessible textbook on robotics that serves learners at all levels. The project covers everything from basic concepts to advanced applications.

## How to Contribute

I welcome contributions in many forms:
- Writing or editing content
- Providing code examples or tutorials
- Reporting bugs or suggesting improvements
- Translating content
- Reviewing pull requests

## Getting Started

### What to work on
The [Frontier](00_Introduction/Frontier.md) is the to-do list, rebuilt from the textbook itself:
- **Most wanted notes:** topics other notes already link to, ranked by how many are waiting, each with the file name to create.
- **Stubs:** notes that exist but need writing.
- **Thin subfields:** parts of robotics with fewer than three notes.
- **Drafts awaiting a review pass**, by chapter.

A part of robotics that isn't on the map at all is welcome too. Add it to `tools/subfields.yml` in the same pull request as its first note.

### Setting up
1. Fork the repository and clone your fork.
2. Open the folder in [Obsidian](https://obsidian.md) as a vault. The vault settings are included: enable community plugins when asked, so the Dataview views work. Any Markdown editor works too.
3. Install the checker: `pip install pyyaml` (Python 3.10+).

### Writing a note
1. Create the file where it belongs (`Title_Case_With_Underscores.md`, one note per topic, no duplicate names).
2. Start it with the schema v2 frontmatter from the [Vault Taxonomy Guide](00_Introduction/Vault_Taxonomy_Guide.md#frontmatter-schema-v2): `title`, `description`, `tags`, `type`, `level`, `subfield`, `status`, `author`, `date`, plus `prerequisites` and `related` where they apply.
3. Use tags from `tools/tags.yml`. If you really need a new one, add it there in the same pull request.
4. Link on first mention with `[[Note_Name]]`. Only link to notes that exist, or to a topic listed on the Frontier.
5. Writing about something that changes fast (robot learning, simulation, software, humanoids, manipulation)? Check it against primary sources: papers, official docs, release notes. List at least three in `sources:` as `"Author or org (Year). Title. URL"`, and set `as_of:` to the current month (`YYYY-MM`).

### Before you open a pull request
```bash
python3 tools/vault.py lint            # schema, tags, prerequisites, unclosed code blocks
python3 tools/vault.py fix-links       # finds links that misspell an existing note (--write fixes them)
python3 tools/vault.py pages --write   # rebuilds the Subfield Atlas, Learning Paths, Frontier and README stats
```
Commit what `pages --write` changes. Continuous integration runs the same checks and builds the website. Two rules always apply: the number of broken links may only go down, and prerequisites may not form a loop.

### Submitting
1. Create a branch for your contribution.
2. Commit with clear, descriptive messages.
3. Open a pull request describing what you added or changed.

## Content Guidelines

- **Writing style:** clear, concise and technical, but written so a newcomer can follow. Explain from first principles before the formalism.
- **Structure:** the deepest entries follow the keystone template: where the word comes from → first principles → maths and physics → a worked example → tooling → a reading list.
- **Three depths:** core notes teach one idea at three depths, so readers can stop where they like. See [Torque and Force Calculations](03_Kinematics_and_Dynamics/02_Dynamics_of_Robot_Manipulators/02_Formulations_and_Calculation/Torque_and_Force_Calculations.md) for the pattern.
  - `## Beginner`: feel it. School maths only, one physical picture.
  - `## Intermediate`: use it. The working equation, a worked example and numbers you can check.
  - `## Advanced`: derive it. Where the equation comes from, code that verifies it, and where it breaks.
  - Each depth says what it needs, ends with a few questions and answers, and tells the reader whether to stop or go on. List the depths in `depths:` and set `level:` to the first one. Put only the beginner section's needs in `prerequisites:`.
- **Show it, too:** put a visual next to each main idea, so a reader can meet it in words, in a picture and in numbers. Every depth of a three-depth note needs at least one, and lint checks this.
  - Curves and geometry: add a function to `tools/figures.py` and run `python3 tools/figures.py`. Compute the curve from its equation, so the picture cannot be wrong.
  - Processes and data flow: a `mermaid` diagram.
  - Motion: animate it only if the movement is the point. The still frame must make sense by itself.
  - Always describe the figure in its alt text, and never rely on colour alone: label the parts.
- **Formatting:** Markdown, with LaTeX maths (`$...$`, `$$...$$`) and fenced code blocks that are always closed.
- **Citations:** always cite your sources and give credit to original authors.

## License

This project is licensed under the MIT License. By contributing, you agree that your contributions will be licensed under its terms.

## How notes are made

Notes are researched and drafted with Claude, then checked before merging: equations and examples recomputed, code run, sources verified with `tools/check_sources.py`. Contributions are reviewed the same way.

## Review Process

Contributions will be reviewed based on clarity, accuracy, and relevance. You can expect feedback within a reasonable timeframe.

## Recognition

All contributors will be recognized in our contributors' list and through social media shout-outs.

## Contact Information

For questions or support, contact me at jmsmith10603@gmail.com. Follow me here: https://x.com/MARKUS_Learn.
