#include <juce_audio_utils/juce_audio_utils.h>
#include <juce_dsp/juce_dsp.h>
#include <complex>
using namespace juce;

constexpr int NB = 24, NS = 8;
static const StringArray TYPES { "Bell", "Low Shelf", "Low Cut", "High Shelf", "High Cut", "Notch", "Band Pass", "Tilt Shelf" };
static const StringArray SLOPES { "6 dB/oct", "12 dB/oct", "18 dB/oct", "24 dB/oct", "36 dB/oct", "48 dB/oct", "72 dB/oct", "96 dB/oct" };
static const StringArray CHANS { "Stereo", "Left", "Right", "Mid", "Side" };
static String pid (const char* n, int i) { return n + String (i); }

struct Coef { double b0, b1, b2, a1, a2; };
struct Design { Coef c[NS]; int n = 0; };

static Design design (int type, double f, double db, double q, int slope, double fs)
{
    Design d; f = jlimit (10.0, fs * 0.49, f);
    const double w = MathConstants<double>::twoPi * f / fs, c = std::cos (w), A = std::pow (10.0, db / 40.0);
    auto add = [&] (double b0, double b1, double b2, double a0, double a1, double a2)
    { d.c[d.n++] = { b0 / a0, b1 / a0, b2 / a0, a1 / a0, a2 / a0 }; };
    if (type == 2 || type == 4)
    {
        const int orders[] { 1, 2, 3, 4, 6, 8, 12, 16 };
        const int N = orders[slope]; const bool hp = type == 2;
        if (N % 2) { const double k = std::tan (w / 2);
            if (hp) add (1, -1, 0, 1 + k, k - 1, 0); else add (k, k, 0, 1 + k, k - 1, 0); }
        for (int i = 0; i < N / 2; ++i)
        {
            double sq = 1.0 / (2.0 * std::sin ((2 * i + 1) * MathConstants<double>::pi / (2 * N)));
            if (i == 0) sq *= q;
            const double al = std::sin (w) / (2 * sq), e = hp ? (1 + c) / 2 : (1 - c) / 2;
            add (e, hp ? -2 * e : 2 * e, e, 1 + al, -2 * c, 1 - al);
        }
        return d;
    }
    const double al = std::sin (w) / (2 * q), s = 2 * std::sqrt (A) * al, p = A + 1, m = A - 1;
    switch (type)
    {
        case 0: add (1 + al * A, -2 * c, 1 - al * A, 1 + al / A, -2 * c, 1 - al / A); break;
        case 1: add (A * (p - m * c + s), 2 * A * (m - p * c), A * (p - m * c - s), p + m * c + s, -2 * (m + p * c), p + m * c - s); break;
        case 3: case 7:
        {
            const double g = type == 7 ? 1.0 / A : 1.0;
            add (g * A * (p + m * c + s), -2 * g * A * (m + p * c), g * A * (p + m * c - s), p - m * c + s, 2 * (m - p * c), p - m * c - s);
            break;
        }
        case 5: add (1, -2 * c, 1, 1 + al, -2 * c, 1 - al); break;
        default: add (al, 0, -al, 1 + al, -2 * c, 1 - al); break;
    }
    return d;
}

struct Preset { const char* name; struct B { int type; float f, g, q; int slope; } b[5]; int n; };
static const Preset PRESETS[] {
    { "Inicio (plano)", {}, 0 },
    { "Voz principal", { {2,90,0,1,3}, {0,300,-3,1.2f,1}, {0,3500,2.5f,0.9f,1}, {3,10000,3,0.7f,1} }, 4 },
    { "Voz urbana brillante", { {2,100,0,1,5}, {0,450,-2.5f,1.5f,1}, {0,5000,3,1,1}, {3,12000,4,0.7f,1} }, 4 },
    { "Bombo con pegada", { {2,28,0,1,3}, {0,60,4,1.2f,1}, {0,350,-4,1.4f,1}, {0,3500,3,1,1} }, 4 },
    { "Bajo / 808", { {2,30,0,1,3}, {1,90,3,0.7f,1}, {0,250,-2.5f,1.2f,1}, {4,9000,0,1,1} }, 4 },
    { "Master suave", { {2,22,0,1,1}, {1,100,1.5f,0.7f,1}, {0,350,-1,0.8f,1}, {3,9000,1.5f,0.7f,1} }, 4 },
    { "Efecto telefono", { {2,400,0,1,5}, {0,1500,5,1,1}, {4,3500,0,1,5} }, 3 },
    { "Quitar barro", { {2,70,0,1,1}, {0,280,-4,1.3f,1} }, 2 } };
constexpr int NP = (int) (sizeof (PRESETS) / sizeof (Preset));

struct Scope { static constexpr int N = 2048; std::atomic<float> x[N] {}; std::atomic<int> w { 0 };
    void push (float v) { const int i = w.load(); x[i].store (v); w.store ((i + 1) % N); } };

class Proc : public AudioProcessor
{
public:
    UndoManager undo;
    AudioProcessorValueTreeState apvts { *this, &undo, "EQ7", layout() };
    Scope pre, post; int program = 0; std::atomic<double> rate { 44100.0 };

    static AudioProcessorValueTreeState::ParameterLayout layout()
    {
        AudioProcessorValueTreeState::ParameterLayout l;
        NormalisableRange<float> fr (10.f, 30000.f); fr.setSkewForCentre (632.f);
        NormalisableRange<float> qr (0.025f, 40.f); qr.setSkewForCentre (1.f);
        for (int i = 0; i < NB; ++i)
        {
            auto n = "Banda " + String (i + 1) + " ";
            l.add (std::make_unique<AudioParameterBool> (ParameterID { pid ("on", i), 1 }, n + "On", false),
                   std::make_unique<AudioParameterChoice> (ParameterID { pid ("type", i), 1 }, n + "Tipo", TYPES, 0),
                   std::make_unique<AudioParameterFloat> (ParameterID { pid ("freq", i), 1 }, n + "Freq", fr, 1000.f),
                   std::make_unique<AudioParameterFloat> (ParameterID { pid ("gain", i), 1 }, n + "Gain", NormalisableRange<float> (-30.f, 30.f), 0.f),
                   std::make_unique<AudioParameterFloat> (ParameterID { pid ("q", i), 1 }, n + "Q", qr, 1.f),
                   std::make_unique<AudioParameterChoice> (ParameterID { pid ("slope", i), 1 }, n + "Pendiente", SLOPES, 1),
                   std::make_unique<AudioParameterChoice> (ParameterID { pid ("ch", i), 1 }, n + "Canal", CHANS, 0));
        }
        l.add (std::make_unique<AudioParameterFloat> (ParameterID { "out", 1 }, "Salida", NormalisableRange<float> (-30.f, 30.f), 0.f),
               std::make_unique<AudioParameterBool> (ParameterID { "bypass", 1 }, "Bypass", false));
        return l;
    }

    Proc() : AudioProcessor (BusesProperties().withInput ("In", AudioChannelSet::stereo()).withOutput ("Out", AudioChannelSet::stereo()))
    {
        for (int i = 0; i < NB; ++i)
        {
            const char* n[] { "on", "type", "freq", "gain", "q", "slope", "ch" };
            for (int k = 0; k < 7; ++k) raw[i][k] = apvts.getRawParameterValue (pid (n[k], i));
        }
    }
    float val (int i, int k) const { return raw[i][k]->load(); }
    void set (const String& id, float v) { auto* p = apvts.getParameter (id); p->setValueNotifyingHost (p->convertTo0to1 (v)); }

    void prepareToPlay (double fs, int) override
    {
        rate = fs;
        for (int i = 0; i < NB; ++i) { zeromem (z[i], sizeof (z[i])); sf[i] = val (i, 2); sg[i] = val (i, 3); sq[i] = val (i, 4); was[i] = false; }
    }
    void releaseResources() override {}
    bool isBusesLayoutSupported (const BusesLayout& b) const override
    {
        const auto o = b.getMainOutputChannelSet();
        return o == b.getMainInputChannelSet() && (o == AudioChannelSet::mono() || o == AudioChannelSet::stereo());
    }
    void processBlock (AudioBuffer<float>& buf, MidiBuffer&) override
    {
        ScopedNoDenormals nd;
        const int len = buf.getNumSamples(); const bool st = buf.getNumChannels() > 1;
        auto* L = buf.getWritePointer (0); auto* R = st ? buf.getWritePointer (1) : L;
        for (int s = 0; s < len; ++s) pre.push (0.5f * (L[s] + R[s]));
        const bool byp = *apvts.getRawParameterValue ("bypass") > 0.5f;
        if (! byp)
        {
            for (int start = 0; start < len; start += 32)
            {
                const int end = jmin (len, start + 32);
                for (int i = 0; i < NB; ++i)
                {
                    const bool on = val (i, 0) > 0.5f;
                    if (! on) { was[i] = false; continue; }
                    if (! was[i]) { zeromem (z[i], sizeof (z[i])); sf[i] = val (i, 2); sg[i] = val (i, 3); sq[i] = val (i, 4); was[i] = true; }
                    sf[i] += 0.25 * (val (i, 2) - sf[i]); sg[i] += 0.25 * (val (i, 3) - sg[i]); sq[i] += 0.25 * (val (i, 4) - sq[i]);
                    const auto d = design ((int) val (i, 1), sf[i], sg[i], sq[i], (int) val (i, 5), rate);
                    const int mode = st ? (int) val (i, 6) : 0;
                    auto run = [&] (double x, int ch)
                    {
                        for (int k = 0; k < d.n; ++k)
                        {
                            const auto& c = d.c[k]; double* v = z[i][ch][k];
                            const double y = c.b0 * x + v[0];
                            v[0] = c.b1 * x - c.a1 * y + v[1]; v[1] = c.b2 * x - c.a2 * y; x = y;
                        }
                        return x;
                    };
                    for (int s = start; s < end; ++s)
                    {
                        if (mode >= 3)
                        {
                            double m = 0.5 * (L[s] + R[s]), side = 0.5 * (L[s] - R[s]);
                            if (mode == 3) m = run (m, 0); else side = run (side, 1);
                            L[s] = (float) (m + side); R[s] = (float) (m - side);
                        }
                        else
                        {
                            if (mode != 2) L[s] = (float) run (L[s], 0);
                            if (st && mode != 1) R[s] = (float) run (R[s], 1);
                        }
                    }
                }
            }
            const float g = Decibels::decibelsToGain (apvts.getRawParameterValue ("out")->load());
            buf.applyGainRamp (0, len, lastGain, g); lastGain = g;
        }
        for (int s = 0; s < len; ++s) post.push (0.5f * (L[s] + R[s]));
    }

    const String getName() const override { return "JDS EQ7 Equalizer"; }
    bool acceptsMidi() const override { return false; }
    bool producesMidi() const override { return false; }
    double getTailLengthSeconds() const override { return 0; }
    bool hasEditor() const override { return true; }
    AudioProcessorEditor* createEditor() override;
    int getNumPrograms() override { return NP; }
    int getCurrentProgram() override { return program; }
    const String getProgramName (int i) override { return PRESETS[i].name; }
    void changeProgramName (int, const String&) override {}
    void setCurrentProgram (int i) override { if (i != program && isPositiveAndBelow (i, NP)) load (i); }
    void load (int idx)
    {
        program = idx; const auto& p = PRESETS[idx];
        for (int i = 0; i < NB; ++i)
        {
            const bool on = i < p.n; set (pid ("on", i), on); set (pid ("ch", i), 0);
            if (! on) continue;
            const auto& b = p.b[i];
            set (pid ("type", i), (float) b.type); set (pid ("freq", i), b.f); set (pid ("gain", i), b.g);
            set (pid ("q", i), b.q); set (pid ("slope", i), (float) b.slope);
        }
        set ("out", 0);
    }
    void getStateInformation (MemoryBlock& m) override
    {
        auto s = apvts.copyState(); s.setProperty ("program", program, nullptr);
        if (auto x = s.createXml()) copyXmlToBinary (*x, m);
    }
    void setStateInformation (const void* data, int size) override
    {
        if (auto x = getXmlFromBinary (data, size))
        { auto t = ValueTree::fromXml (*x); program = t.getProperty ("program", 0); apvts.replaceState (t); }
    }
    ValueTree other; bool isB = false;
private:
    std::atomic<float>* raw[NB][7];
    double z[NB][2][NS][2] {}, sf[NB] {}, sg[NB] {}, sq[NB] {};
    bool was[NB] {}; float lastGain = 1.f;
};

static const Colour BG (0xffcdeafa), PANEL (0xffffffff), INK (0xff123a5c), ACC (0xff0a78c2);

class Editor : public AudioProcessorEditor, private Timer
{
    using SA = AudioProcessorValueTreeState::SliderAttachment;
    using CA = AudioProcessorValueTreeState::ComboBoxAttachment;
    using BA = AudioProcessorValueTreeState::ButtonAttachment;
    Proc& p; LookAndFeel_V4 lf;
    Slider freq, gain, q, out; ComboBox type, slope, chan, preset, analyzer, range;
    TextButton ab { "A" }, undoB { "Deshacer" }, redoB { "Rehacer" }, del { "Borrar banda" };
    ToggleButton bypass { "Bypass" }, on { "Activa" };
    std::unique_ptr<SA> fa, ga, qa, oa; std::unique_ptr<CA> ta, sa, ca; std::unique_ptr<BA> onAtt, ba;
    int sel = -1; dsp::FFT fft { 11 }; float spec[2][1024] {};
    const Rectangle<float> graph { 20, 70, 1160, 490 };

    float dbMax() const { const float r[] { 3, 6, 12, 30 }; return r[jmax (0, range.getSelectedItemIndex())]; }
    float fx (double f) const { return graph.getX() + graph.getWidth() * (float) (std::log (f / 10.0) / std::log (3000.0)); }
    double xf (float x) const { return 10.0 * std::pow (3000.0, jlimit (0.f, 1.f, (x - graph.getX()) / graph.getWidth())); }
    float gy (double db) const { return graph.getCentreY() - (float) db / dbMax() * graph.getHeight() * 0.46f; }
    float yg (float y) const { return jlimit (-30.f, 30.f, (graph.getCentreY() - y) / (graph.getHeight() * 0.46f) * dbMax()); }
    static bool hasGain (int t) { return t == 0 || t == 1 || t == 3 || t == 7; }
    Point<float> node (int i) const { return { fx (p.val (i, 2)), gy (hasGain ((int) p.val (i, 1)) ? p.val (i, 3) : 0.f) }; }
    Colour colour (int i) const { return Colour::fromHSV (std::fmod (0.58f + i * 0.137f, 1.f), 0.75f, 0.8f, 1.f); }
    int hit (Point<float> m) const { for (int i = 0; i < NB; ++i) if (p.val (i, 0) > 0.5f && node (i).getDistanceFrom (m) < 11) return i; return -1; }

    void select (int i)
    {
        fa.reset(); ga.reset(); qa.reset(); ta.reset(); sa.reset(); ca.reset(); onAtt.reset(); sel = i;
        for (Component* c : std::initializer_list<Component*> { &freq, &gain, &q, &type, &slope, &chan, &on, &del }) c->setEnabled (i >= 0);
        if (i < 0) return;
        auto& s = p.apvts;
        fa = std::make_unique<SA> (s, pid ("freq", i), freq); ga = std::make_unique<SA> (s, pid ("gain", i), gain);
        qa = std::make_unique<SA> (s, pid ("q", i), q); ta = std::make_unique<CA> (s, pid ("type", i), type);
        sa = std::make_unique<CA> (s, pid ("slope", i), slope); ca = std::make_unique<CA> (s, pid ("ch", i), chan);
        onAtt = std::make_unique<BA> (s, pid ("on", i), on);
        freq.setNumDecimalPlacesToDisplay (1); gain.setNumDecimalPlacesToDisplay (2); q.setNumDecimalPlacesToDisplay (3);
    }
    void knob (Slider& s, const String& suffix, int x)
    {
        s.setSliderStyle (Slider::RotaryHorizontalVerticalDrag); s.setTextBoxStyle (Slider::TextBoxBelow, false, 100, 20);
        s.setTextValueSuffix (suffix); s.setBounds (x, 590, 110, 105); addAndMakeVisible (s);
    }
    void box (ComboBox& c, const StringArray& items, int x, int y, int w)
    { c.addItemList (items, 1); c.setBounds (x, y, w, 28); addAndMakeVisible (c); }
    void button (Button& b, int x, int y, int w) { b.setBounds (x, y, w, 28); addAndMakeVisible (b); }

public:
    Editor (Proc& pr) : AudioProcessorEditor (pr), p (pr)
    {
        lf.setColourScheme (LookAndFeel_V4::getLightColourScheme());
        lf.setColour (Slider::rotarySliderFillColourId, ACC); lf.setColour (Slider::thumbColourId, INK);
        lf.setColour (ToggleButton::textColourId, INK); lf.setColour (ToggleButton::tickColourId, ACC);
        setLookAndFeel (&lf);
        StringArray names; for (auto& pre : PRESETS) names.add (pre.name);
        box (preset, names, 420, 20, 260); preset.setSelectedItemIndex (p.program, dontSendNotification);
        preset.onChange = [this] { p.undo.beginNewTransaction(); p.load (preset.getSelectedItemIndex()); select (-1); };
        button (ab, 700, 20, 50); button (undoB, 760, 20, 90); button (redoB, 860, 20, 90); button (bypass, 1080, 20, 100);
        ab.setButtonText (p.isB ? "B" : "A");
        ab.onClick = [this]
        {
            auto now = p.apvts.copyState();
            auto next = p.other.isValid() ? p.other : now.createCopy();
            p.other = now; p.apvts.replaceState (next); p.isB = ! p.isB; ab.setButtonText (p.isB ? "B" : "A"); select (-1);
        };
        undoB.onClick = [this] { p.undo.undo(); }; redoB.onClick = [this] { p.undo.redo(); };
        box (type, TYPES, 30, 600, 170); box (slope, SLOPES, 30, 640, 170); box (chan, CHANS, 610, 600, 150);
        button (on, 610, 640, 90); button (del, 610, 675, 150);
        knob (freq, " Hz", 230); knob (gain, " dB", 350); knob (q, "", 470); knob (out, " dB", 1060);
        box (analyzer, { "Analizador Pre+Post", "Analizador Pre", "Analizador Post", "Analizador Off" }, 820, 600, 200);
        box (range, { "Rango 3 dB", "Rango 6 dB", "Rango 12 dB", "Rango 30 dB" }, 820, 640, 200);
        analyzer.setSelectedItemIndex (0); range.setSelectedItemIndex (2);
        oa = std::make_unique<SA> (p.apvts, "out", out); ba = std::make_unique<BA> (p.apvts, "bypass", bypass);
        del.onClick = [this] { if (sel >= 0) { p.undo.beginNewTransaction(); p.set (pid ("on", sel), 0); select (-1); } };
        select (-1); setSize (1200, 720); startTimerHz (30);
    }
    ~Editor() override { setLookAndFeel (nullptr); }

    void timerCallback() override
    {
        Scope* sc[] { &p.pre, &p.post };
        for (int k = 0; k < 2; ++k)
        {
            float d[4096] {}; const int w = sc[k]->w.load();
            for (int i = 0; i < 2048; ++i)
                d[i] = sc[k]->x[(w + i) % 2048].load() * (0.5f - 0.5f * std::cos (MathConstants<float>::twoPi * i / 2047.f));
            fft.performFrequencyOnlyForwardTransform (d);
            for (int i = 0; i < 1024; ++i) spec[k][i] = jmax (Decibels::gainToDecibels (d[i] / 512.f, -90.f), spec[k][i] - 2.5f);
        }
        repaint();
    }
    void paint (Graphics& g) override
    {
        g.fillAll (BG);
        g.setColour (INK); g.setFont (FontOptions (26.f, Font::bold)); g.drawText ("JDS EQ7 Equalizer", 20, 18, 300, 32, Justification::centredLeft);
        g.setColour (PANEL); g.fillRoundedRectangle (graph, 10); g.fillRoundedRectangle (20, 575, 1160, 135, 10);
        g.setFont (FontOptions (12.f));
        for (int f : { 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000 })
        {
            g.setColour (INK.withAlpha (0.12f)); g.drawVerticalLine ((int) fx (f), graph.getY(), graph.getBottom());
            g.setColour (INK); g.drawText (f < 1000 ? String (f) : String (f / 1000) + "k", (int) fx (f) - 20, 542, 40, 16, Justification::centred);
        }
        for (int i = -2; i <= 2; ++i)
        {
            const float db = dbMax() * i / 2.f;
            g.setColour (INK.withAlpha (i == 0 ? 0.4f : 0.12f)); g.drawHorizontalLine ((int) gy (db), graph.getX(), graph.getRight());
            g.setColour (INK); g.drawText (String (db, 1), 1135, (int) gy (db) - 14, 40, 14, Justification::right);
        }
        g.setColour (INK);
        g.drawText ("FREQ", 230, 692, 110, 16, Justification::centred); g.drawText ("GAIN", 350, 692, 110, 16, Justification::centred);
        g.drawText ("Q", 470, 692, 110, 16, Justification::centred); g.drawText ("SALIDA", 1060, 692, 110, 16, Justification::centred);
        Graphics::ScopedSaveState save (g); g.reduceClipRegion (graph.toNearestInt());
        const double fs = p.rate; const int an = analyzer.getSelectedItemIndex();
        for (int k = 0; k < 2; ++k)
        {
            if (an == 3 || (an == 1 && k == 1) || (an == 2 && k == 0)) continue;
            Path path; path.startNewSubPath (graph.getBottomLeft());
            for (float x = graph.getX(); x <= graph.getRight(); x += 3)
            {
                const int bin = jlimit (0, 1023, (int) (xf (x) * 2048 / fs));
                path.lineTo (x, jmap (spec[k][bin], -90.f, 0.f, graph.getBottom(), graph.getY()));
            }
            path.lineTo (graph.getBottomRight()); g.setColour ((k ? ACC : INK).withAlpha (0.15f)); g.fillPath (path);
        }
        Design d[NB];
        for (int i = 0; i < NB; ++i)
            if (p.val (i, 0) > 0.5f) d[i] = design ((int) p.val (i, 1), p.val (i, 2), p.val (i, 3), p.val (i, 4), (int) p.val (i, 5), fs);
        auto mag = [&] (const Design& ds, double f)
        {
            const auto z = std::polar (1.0, -MathConstants<double>::twoPi * jmin (f, fs * 0.499) / fs);
            double db = 0;
            for (int k = 0; k < ds.n; ++k)
            {
                const auto& c = ds.c[k];
                db += 20 * std::log10 (std::abs ((c.b0 + c.b1 * z + c.b2 * z * z) / (1.0 + c.a1 * z + c.a2 * z * z)) + 1e-12);
            }
            return db;
        };
        Path total; Path each[NB];
        for (float x = graph.getX(); x <= graph.getRight(); x += 2)
        {
            double sum = 0;
            for (int i = 0; i < NB; ++i)
            {
                if (d[i].n == 0) continue;
                const double m = mag (d[i], xf (x)); sum += m;
                if (x == graph.getX()) each[i].startNewSubPath (x, gy (m)); else each[i].lineTo (x, gy (jmax (-100.0, m)));
            }
            const float y = gy (jmax (-100.0, sum));
            if (x == graph.getX()) total.startNewSubPath (x, y); else total.lineTo (x, y);
        }
        for (int i = 0; i < NB; ++i) if (d[i].n) { g.setColour (colour (i).withAlpha (0.6f)); g.strokePath (each[i], PathStrokeType (1.3f)); }
        g.setColour (ACC); g.strokePath (total, PathStrokeType (3.f));
        for (int i = 0; i < NB; ++i)
        {
            if (p.val (i, 0) < 0.5f) continue;
            const auto n = node (i);
            g.setColour (colour (i)); g.fillEllipse (n.x - 9, n.y - 9, 18, 18);
            g.setColour (i == sel ? INK : PANEL); g.drawEllipse (n.x - 9, n.y - 9, 18, 18, 2.5f);
        }
        if (total.getLength() > 0 && sel < 0)
        { g.setColour (INK.withAlpha (0.5f)); g.drawText ("Doble clic para crear una banda  |  arrastrar: freq y gain  |  rueda: Q", 30, 80, 600, 18, Justification::left); }
    }
    void mouseDown (const MouseEvent& e) override { p.undo.beginNewTransaction(); if (graph.contains (e.position)) select (hit (e.position)); }
    void mouseDrag (const MouseEvent& e) override
    {
        if (sel < 0 || ! graph.contains (e.mouseDownPosition)) return;
        p.set (pid ("freq", sel), (float) xf (e.position.x));
        if (hasGain ((int) p.val (sel, 1))) p.set (pid ("gain", sel), yg (e.position.y));
    }
    void mouseDoubleClick (const MouseEvent& e) override
    {
        if (! graph.contains (e.position)) return;
        const int h = hit (e.position);
        if (h >= 0) { p.set (pid ("on", h), 0); select (-1); return; }
        for (int i = 0; i < NB; ++i)
        {
            if (p.val (i, 0) > 0.5f) continue;
            const float f = (float) xf (e.position.x);
            const int t = f < 30 ? 2 : f > 12000 ? 3 : 0;
            p.set (pid ("type", i), (float) t); p.set (pid ("freq", i), f); p.set (pid ("gain", i), t == 2 ? 0.f : yg (e.position.y));
            p.set (pid ("q", i), 1); p.set (pid ("ch", i), 0); p.set (pid ("on", i), 1); select (i); return;
        }
    }
    void mouseWheelMove (const MouseEvent&, const MouseWheelDetails& w) override
    { if (sel >= 0) p.set (pid ("q", sel), jlimit (0.025f, 40.f, p.val (sel, 4) * std::pow (2.f, w.deltaY))); }
};

AudioProcessorEditor* Proc::createEditor() { return new Editor (*this); }
AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new Proc(); }
