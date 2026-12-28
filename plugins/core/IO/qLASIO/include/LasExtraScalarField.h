#pragma once

// ##########################################################################
// #                                                                        #
// #                CLOUDCOMPARE PLUGIN: LAS-IO Plugin                      #
// #                                                                        #
// #  This program is free software; you can redistribute it and/or modify  #
// #  it under the terms of the GNU General Public License as published by  #
// #  the Free Software Foundation; version 2 of the License.               #
// #                                                                        #
// #  This program is distributed in the hope that it will be useful,       #
// #  but WITHOUT ANY WARRANTY; without even the implied warranty of        #
// #  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the         #
// #  GNU General Public License for more details.                          #
// #                                                                        #
// #                   COPYRIGHT: Thomas Montaigu                           #
// #                                                                        #
// ##########################################################################

// qCC_db
#include <ccScalarField.h>

// System
#include <cstdint>
#include <string>
#include <vector>

class QDataStream;
class QString;

class ccPointCloud;

struct laszip_header;
struct laszip_vlr;
using laszip_vlr_struct = laszip_vlr;

/// This serves the same purpose as LasScalarField but for extra bytes
class LasExtraScalarField
{
  public:
	/// When the extra dimension in an array type, it can have
	/// at most 3 elements.
	///
	/// Eg: A Color extra array dimension with 3 elements,
	/// so that each points have Color[0], Color[1], Color[2] as
	/// in a single extra dimension definition.
	static constexpr unsigned MAX_DIM_SIZE         = 3;
	static constexpr unsigned MAX_NAME_SIZE        = 32;
	static constexpr unsigned MAX_DESCRIPTION_SIZE = 32;

	enum class DimensionSize
	{
		One   = 1,
		Two   = 2,
		Three = 3,
	};

	/// Data types available LAS Extra Field
	enum DataType
	{
		Undocumented = 0,
		u8           = 1,
		i8,
		u16,
		i16,
		u32,
		i32,
		u64,
		i64,
		f32,
		f64,
		Invalid,
	};

	enum Kind
	{
		Signed,
		Unsigned,
		Floating,
	};

  public:
	LasExtraScalarField() = default;

	/// Writes the extra field descriptor to a data stream, as it would be stored in an "Extra Bytes" VLR or EVLR
	void toDataStream(QDataStream& dataStream) const;
	/// Writes the extra field descriptor to a data stream, as it would be stored in an "Extra Bytes" VLR or EVLR
	void fromDataStream(QDataStream& dataStream);

	/// Saves the Extra Scalar Fields to a QDataStream (to QVariant/meta-data)
	friend QDataStream& operator<<(QDataStream& dataStream, const LasExtraScalarField& extraScalarField);
	/// Loads the Extra Scalar Fields from a QDataStream (to QVariant/meta-data)
	friend QDataStream& operator>>(QDataStream& dataStream, LasExtraScalarField& extraScalarField);

  public:
	/// Size of the description of a single extra field, as stored in an "Extra Bytes" VLR
	static constexpr size_t VLR_FIELD_SIZE_BYTES = 192;

	/// The payload length of a VLR is stored on 16 bits, so an "Extra Bytes" VLR cannot
	/// describe more fields than this.
	/// Files with more of them have to store the descriptor in an EVLR.
	static constexpr size_t MAX_EXTRA_FIELDS_IN_VLR = 65535 / VLR_FIELD_SIZE_BYTES;

  public: // Static Helper functions that works on collection of LasExtraScalarFields
	/// Reads the "Extra Bytes" descriptor from the VLR or, if there is none, from the EVLR (read from the file itself)
	static std::vector<LasExtraScalarField> ParseExtraScalarFields(const laszip_header& laszipHeader, const QString& fileName);
	static std::vector<LasExtraScalarField> ParseExtraScalarFields(const laszip_vlr_struct& extraBytesVlr);
	static std::vector<LasExtraScalarField> ParseExtraScalarFields(const char* data, size_t size);
	static void                             InitExtraBytesVlr(laszip_vlr_struct&                      vlr,
	                                                          const std::vector<LasExtraScalarField>& extraFields);
	static void                             UpdateByteOffsets(std::vector<LasExtraScalarField>& extraFields);
	static unsigned                         TotalExtraBytesSize(const std::vector<LasExtraScalarField>& extraScalarFields);
	static void                             MatchExtraBytesToScalarFields(std::vector<LasExtraScalarField>& extraScalarFields,
	                                                                      const ccPointCloud&               pointCloud);

  public: // methods
	// LAS Spec integer value for the type
	uint8_t typeCode() const;

	// Properties we can derive from the type attribute
	unsigned    elementSize() const;
	unsigned    numElements() const;
	unsigned    byteSize() const;
	Kind        kind() const;
	std::string typeName() const;

	// Properties we can derive from the type options attribute
	bool noDataIsRelevant() const;
	bool minIsRelevant() const;
	bool maxIsRelevant() const;
	bool scaleIsRelevant() const;
	bool offsetIsRelevant() const;

	void setOffsetIsRelevant(bool isRelevant);
	void setScaleIsRelevant(bool isRelevant);

	void resetScalarFieldsPointers();

	static std::tuple<DataType, DimensionSize> DataTypeFromValue(uint8_t value);

  public: // Data members
	DataType      type{Undocumented};
	DimensionSize dimensions{DimensionSize::One};
	// These fields are from the vlr itself
	uint8_t options{0};
	// +1 for the NUL: a name that uses all 32 bytes has none in the file
	char    name[MAX_NAME_SIZE + 1]           = "";
	char    description[MAX_DESCRIPTION_SIZE] = "";
	uint8_t noData[MAX_DIM_SIZE][8]           = {0};
	uint8_t mins[MAX_DIM_SIZE][8]             = {0};
	uint8_t maxs[MAX_DIM_SIZE][8]             = {0};
	double  scales[MAX_DIM_SIZE]              = {0.0};
	double  offsets[MAX_DIM_SIZE]             = {0.0};

	// These are added by us
	unsigned              byteOffset{0};
	ccScalarField::Shared scalarFields[MAX_DIM_SIZE];
	// TODO explain better
	// This strings store the name of the field in CC,
	// Extra fields name may clash with existing scalar fields name
	// (eg: the user calls one of his extra field "Intensity")
	// we have to alter the real name
	char ccName[MAX_NAME_SIZE + 8] = {0};
};

template <int NameSize, int PointerCount>
/// Utility class to read older BIN files
struct alignas(8) LasExtraScalarFieldDumpTpl
{
	int32_t  type;
	int32_t  dimensions;
	uint8_t  options;
	char     name[NameSize];
	char     description[32];
	uint8_t  noData[3][8];
	uint8_t  mins[3][8];
	uint8_t  maxs[3][8];
	double   scales[3];
	double   offsets[3];
	unsigned byteOffset;
	uint64_t scalarFields[PointerCount];
	char     ccName[40];

	void ToLasExtraScalarField(LasExtraScalarField& e) const
	{
		e.type       = static_cast<LasExtraScalarField::DataType>(type);
		e.dimensions = static_cast<LasExtraScalarField::DimensionSize>(dimensions);
		e.options    = options;
		static_assert(LasExtraScalarField::MAX_NAME_SIZE + 1 >= NameSize, "MAX_NAME_SIZE must be >= NameSize");
		strncpy(e.name, name, NameSize);
		static_assert(LasExtraScalarField::MAX_DESCRIPTION_SIZE >= 32, "MAX_DESCRIPTION_SIZE must be >= 32");
		strncpy(e.description, description, 32);
		static_assert(LasExtraScalarField::MAX_DIM_SIZE >= 3, "MAX_DIM_SIZE must be >= 3");
		for (int i = 0; i < 3; ++i)
		{
			memcpy(e.noData[i], noData[i], 8);
			memcpy(e.mins[i], mins[i], 8);
			memcpy(e.maxs[i], maxs[i], 8);
			e.scales[i]  = scales[i];
			e.offsets[i] = offsets[i];
		}
		e.byteOffset = byteOffset;
		static_assert(LasExtraScalarField::MAX_NAME_SIZE + 8 >= 40, "MAX_NAME_SIZE + 8 must be >= 40");
		strncpy(e.ccName, ccName, 40);
	}
};
using LasExtraScalarFieldPre2026SEP28  = LasExtraScalarFieldDumpTpl<32, 3>; /// Before 28 Sept 2026
using LasExtraScalarFieldPost2026SEP28 = LasExtraScalarFieldDumpTpl<33, 6>; /// After 28 Sept 2026 (2.14.beta2 to 2.14.0)
static_assert(sizeof(LasExtraScalarFieldPre2026SEP28) == 272);
static_assert(sizeof(LasExtraScalarFieldPost2026SEP28) == 296);
