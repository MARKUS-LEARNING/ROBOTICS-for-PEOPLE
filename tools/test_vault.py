"""Edge cases where vault.py must agree with Obsidian. Run: python3 -m unittest discover -s tools"""
import os, sys, tempfile, textwrap, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import figures, vault


def note(body, fm='title: T\ntags:\n  - a\n'):
    with tempfile.NamedTemporaryFile('w', suffix='.md', delete=False, encoding='utf-8') as f:
        f.write(f'---\n{fm}---\n{textwrap.dedent(body)}')
    try:
        return vault.load_note(f.name)
    finally:
        os.unlink(f.name)


class Links(unittest.TestCase):
    def test_alias_heading_embed(self):
        n = note('See [[Forward_Kinematics#Example|FK]] and ![[diagram.png]].')
        self.assertEqual([(l.target, l.heading, l.alias, l.embed) for l in n.links],
                         [('Forward_Kinematics', 'Example', 'FK', False), ('diagram.png', None, None, True)])

    def test_escaped_pipe_in_table(self):
        n = note('| a | [[Piezoelectricity\\|piezoelectric]] |')
        self.assertEqual((n.links[0].target, n.links[0].alias), ('Piezoelectricity', 'piezoelectric'))

    def test_code_is_not_linked(self):
        n = note('```dataview\nLIST WHERE contains(file.outlinks, [[Robots]])\n```\nand `[[Inline]]` but [[Real]]')
        self.assertEqual([l.target for l in n.links], ['Real'])

    def test_frontmatter_links(self):
        n = note('body', fm='title: T\nrelated:\n  - "[[SLAM]]"\n')
        self.assertEqual([(l.target, l.source) for l in n.links], [('SLAM', 'frontmatter')])

    def test_markdown_links(self):
        n = note('[folder](../13_Tools/) [site](https://x.org) [n](Other.md#h) [top](#top)')
        self.assertEqual([(l.target, l.relative) for l in n.links], [('../13_Tools/', True), ('Other.md', True)])

    def test_resolution_case_and_unicode(self):
        v = vault.Vault()
        real = v.notes[0]
        upper = vault.Link(target=real.name.upper(), heading=None, alias=None, embed=False, source='body')
        self.assertIs(v.resolve(upper, real), real)
        missing = vault.Link(target='No_Such_Note_xyz', heading=None, alias=None, embed=False, source='body')
        self.assertIsNone(v.resolve(missing, real))


class FixLinks(unittest.TestCase):
    def test_rewrites_outside_code_and_keeps_display_text(self):
        fix = {'Machine Learning': 'Machine_Learning', 'Reinforcement Learning (RL)': 'Reinforcement_Learning'}.get
        text = ('See [[Machine Learning]] and [[Reinforcement Learning (RL)|RL]].\n'
                '| t | [[Machine Learning\\|ML]] |\n'
                '`[[Machine Learning]]` stays\n```dataview\nLIST WHERE contains(file.outlinks, [[Machine Learning]])\n```')
        out, n = vault.fix_links_in(text, fix)
        self.assertEqual(n, 3)
        self.assertIn('See [[Machine_Learning|Machine Learning]] and [[Reinforcement_Learning|RL]].', out)
        self.assertIn('| t | [[Machine_Learning\\|ML]] |', out)
        self.assertIn('`[[Machine Learning]]` stays', out)
        self.assertIn('contains(file.outlinks, [[Machine Learning]])', out)


class Freshness(unittest.TestCase):
    def test_trim_related_removes_only_listed_targets(self):
        fm = 'title: T\nrelated:\n  - "[[Keep]]"\n  - "[[Stray Topic]]"\n  - "[[Stray Topic|alias]]"\ntags:\n  - "[[Stray Topic]]"'
        out, n = vault.trim_related_text(fm, {'stray topic'})
        self.assertEqual(n, 2)
        self.assertEqual(out, 'title: T\nrelated:\n  - "[[Keep]]"\ntags:\n  - "[[Stray Topic]]"')

    def test_as_of_needs_three_sources_in_the_right_format(self):
        v = vault.Vault(); schema = vault.load_yaml('schema.yml'); tm = vault.TagMap()
        fm = ('title: T\ndescription: d\ntags:\n  - ros\ntype: concept\nlevel: beginner\nsubfield:\n  - software\n'
              'status: draft\nauthor: Jordan_Smith\ndate: 2026-01-01\nas_of: 2026-13\nsources:\n  - "No year or url"\n'
              '  - "DeepMind (2025). MuJoCo. https://mujoco.org"\n')
        n = note('body', fm=fm); L = vault.Lint()
        vault.check_note(n, v, schema, tm, set(vault.load_yaml('subfields.yml')['subfields']), L)
        rules = {r for _, r, _, _ in L.items}
        self.assertTrue({'field-month', 'source-format', 'sources-required'} <= rules, rules)

    def test_generated_whats_new_page(self):
        out = vault.page_whats_new(vault.Book(vault.Vault()))
        self.assertIn('## Recently added', out)


class Depths(unittest.TestCase):
    FM = 'title: T\nlevel: beginner\ndepths:\n  - beginner\n  - intermediate\n  - advanced\n'

    def rules(self, body, fm=FM):
        L = vault.Lint(); vault.check_depths(note(body, fm=fm), L)
        return {r for _, r, _, _ in L.items}

    def test_matching_sections_pass(self):
        self.assertEqual(self.rules('## Beginner: feel it\n![a](a.svg)\n## Intermediate: use it\n```mermaid\nx\n```\n## Advanced: derive it\n![c](c.svg)\n'), set())

    def test_missing_section_and_wrong_level_fail(self):
        self.assertEqual(self.rules('## Beginner\n![a](a.svg)\n## Advanced\n![b](b.svg)\n'), {'depths-sections'})
        self.assertEqual(self.rules('## Beginner\n![a](a.svg)\n## Intermediate\nwords\n## Advanced\n![](c.svg)\n'), {'depths-visual'})
        self.assertEqual(self.rules('## Intermediate\n![a](a.svg)\n## Advanced\n![b](b.svg)\n', 'title: T\nlevel: advanced\ndepths:\n  - intermediate\n  - advanced\n'), {'depths-level'})
        self.assertEqual(self.rules('', 'title: T\ndepths:\n  - advanced\n  - beginner\n'), {'depths-value'})


class Figures(unittest.TestCase):
    def test_committed_figures_match_the_script(self):
        self.assertEqual(figures.main(['--check']), 0, 'run `python3 tools/figures.py` and commit the result')


class LearningPaths(unittest.TestCase):
    def test_student_path_is_complete_ordered_and_includes_maths(self):
        b = vault.Book(vault.Vault()); stages = vault.student_stages(b); seen = set()
        for _, _, notes in stages:
            for n in notes:
                self.assertNotIn(n.path, seen)
                for p in b.prereq[n.path]:
                    self.assertIn(p.path, seen, f'{n.name} comes before its prerequisite {p.name}')
                seen.add(n.path)
        for stage in stages[:2]:
            self.assertTrue(any(n.path.startswith('02_') for n in stage[2]), f'no maths in {stage[0]}')
        self.assertEqual({n.frontmatter['level'] for n in stages[0][2]}, {'beginner'})


    def test_layered_notes_link_to_the_right_depth(self):
        b = vault.Book(vault.Vault()); n = next(n for n in b.notes if n.name == 'Torque_and_Force_Calculations')
        self.assertIn('[[Torque_and_Force_Calculations#Intermediate use it|', vault.depth_link(b, n, 'intermediate'))


class Tags(unittest.TestCase):
    def test_inline_tags_need_whitespace(self):
        n = note('#start and mid #ok, "#quoted" x#no `#code` #123 #v2/sub')
        self.assertEqual(n.inline_tags, ['start', 'ok', 'v2/sub'])

    def test_invalid_frontmatter_tags(self):
        n = note('x', fm='title: T\ntags:\n  - c++\n  - human factors\n  - ros\n')
        self.assertEqual(n.invalid_tags, ['c++', 'human factors'])
        self.assertEqual(n.tags, ['ros'])

    def test_tag_mapping(self):
        tm = vault.TagMap()
        self.assertEqual(tm.canonical('ROS2'), 'ros2')
        self.assertEqual(tm.canonical('Actuator'), 'actuators')
        self.assertEqual(tm.canonical('human factors'), 'human-factors')
        self.assertIsNone(tm.canonical('robotics'))
        self.assertIsNone(tm.canonical('tutorial'))   # becomes `type: tutorial`


class SuggestTags(unittest.TestCase):
    def test_phrases_headings_and_existing(self):
        n = note('# Model Predictive Control\nMPC solves an optimal control problem. Optimal control again.\n'
                 'A word on kalman.\n', fm='title: T\ntags:\n  - mpc\n')
        got = vault.suggest_tags(n, ['mpc', 'optimal-control', 'kalman-filter', 'model-predictive-control'], min_hits=2)
        self.assertEqual(got, ['model-predictive-control', 'optimal-control'])   # mpc already tagged; kalman alone is not "kalman filter"


if __name__ == '__main__':
    unittest.main()
