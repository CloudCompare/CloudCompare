// qLASIO
#include <LasExtraScalarField.h>
#include <LasVlr.h>

// Qt
#include <QDataStream>
#include <QObject>
#include <QTest>

// System
#include <cstring>

namespace
{
	// The LasExtraScalarField structure, as it was dumped in the BIN files by the previous (64 bits) versions
	template <int NameSize, int PointerCount>
	struct Dump
	{
		int32_t type;
		int32_t dimensions;
		uint8_t options;
		char    name[NameSize];
		char    description[32];
		uint8_t noData[3][8];
		uint8_t mins[3][8];
		uint8_t maxs[3][8];
		alignas(8) double scales[3];
		double   offsets[3];
		uint32_t byteOffset;
		alignas(8) uint64_t scalarFields[PointerCount];
		char ccName[40];
	};
	using OldDump  = Dump<32, 3>; // before 28 Sept 2026
	using Dump2140 = Dump<33, 6>; // 2.14.beta2 to 2.14.0
	static_assert(sizeof(OldDump) == 272);
	static_assert(sizeof(Dump2140) == 296);

	LasExtraScalarField Field(const char* name, LasExtraScalarField::DataType type, int dimensions = 1)
	{
		LasExtraScalarField field;
		field.type       = type;
		field.dimensions = static_cast<LasExtraScalarField::DimensionSize>(dimensions);
		field.options    = 30; // min, max, scale and offset
		strcpy(field.name, name);
		strcpy(field.description, "some description");
		for (int d = 0; d < dimensions; ++d)
		{
			memset(field.noData[d], 0x10 + d, 8);
			memset(field.mins[d], 0x20 + d, 8);
			memset(field.maxs[d], 0x30 + d, 8);
			field.scales[d]  = 0.01 * (d + 1);
			field.offsets[d] = 100.0 + d;
		}
		return field;
	}

	template <class D>
	QByteArray DumpFields(const std::vector<LasExtraScalarField>& fields)
	{
		QByteArray  bytes;
		QDataStream stream(&bytes, QIODevice::WriteOnly);
		stream << quint64(0) << static_cast<quint64>(fields.size()); // no VLR
		for (const LasExtraScalarField& field : fields)
		{
			D dump;
			memset(&dump, 0, sizeof(D));
			dump.type       = static_cast<int32_t>(field.type);
			dump.dimensions = static_cast<int32_t>(field.dimensions);
			dump.options    = field.options;
			memcpy(dump.name, field.name, 32);
			memcpy(dump.description, field.description, sizeof(dump.description));
			memcpy(dump.noData, field.noData, sizeof(dump.noData));
			memcpy(dump.mins, field.mins, sizeof(dump.mins));
			memcpy(dump.maxs, field.maxs, sizeof(dump.maxs));
			memcpy(dump.scales, field.scales, sizeof(dump.scales));
			memcpy(dump.offsets, field.offsets, sizeof(dump.offsets));
			stream.writeRawData(reinterpret_cast<const char*>(&dump), sizeof(D));
		}
		return bytes;
	}

	// Reads the extra fields, and compares them with the expected ones
	void Check(QByteArray bytes, const std::vector<LasExtraScalarField>& expected)
	{
		// the next meta-data in the BIN file: the reader must stop right before it
		const QString nextKey("LAS.version.major");
		{
			QDataStream stream(&bytes, QIODevice::Append);
			stream << nextKey << QVariant(1);
		}

		QDataStream stream(bytes);
		LasVlr      vlr;
		QString     key;
		stream >> vlr >> key;
		QCOMPARE(key, nextKey);

		QCOMPARE(vlr.extraScalarFields.size(), expected.size());
		for (size_t i = 0; i < expected.size(); ++i)
		{
			const LasExtraScalarField& f = vlr.extraScalarFields[i];
			const LasExtraScalarField& e = expected[i];
			QCOMPARE(f.type, e.type);
			QCOMPARE(f.numElements(), e.numElements());
			QCOMPARE(f.options, e.options);
			QCOMPARE(QString(f.name), QString(e.name));
			QCOMPARE(QString(f.description), QString(e.description));
			for (unsigned d = 0; d < e.numElements(); ++d)
			{
				QVERIFY(memcmp(f.noData[d], e.noData[d], 8) == 0);
				QVERIFY(memcmp(f.mins[d], e.mins[d], 8) == 0);
				QVERIFY(memcmp(f.maxs[d], e.maxs[d], 8) == 0);
				QCOMPARE(f.scales[d], e.scales[d]);
				QCOMPARE(f.offsets[d], e.offsets[d]);
			}
		}
	}

	const LasExtraScalarField Range     = Field("Range", LasExtraScalarField::f32);
	const LasExtraScalarField Amplitude = Field("Amplitude", LasExtraScalarField::i32);
	const LasExtraScalarField Normal    = Field("Normal", LasExtraScalarField::f32, 3);
} // namespace

// LAS extra fields stored in the meta-data of a cloud (BIN files)
class TestLasVlrMetadata : public QObject
{
	Q_OBJECT

  private slots:

	void readOld()
	{
		Check(DumpFields<OldDump>({Range, Amplitude}), {Range, Amplitude});
	}

	void read2140()
	{
		Check(DumpFields<Dump2140>({Amplitude}), {Amplitude});
		Check(DumpFields<Dump2140>({Range, Amplitude}), {Range, Amplitude});
	}

	void writeAndRead()
	{
		LasVlr vlr;
		vlr.extraScalarFields = {Range, Amplitude, Normal};

		QByteArray  bytes;
		QDataStream stream(&bytes, QIODevice::WriteOnly);
		stream << vlr;
		Check(bytes, vlr.extraScalarFields);
	}
};

QTEST_GUILESS_MAIN(TestLasVlrMetadata)
#include "TestLasVlrMetadata.moc"
