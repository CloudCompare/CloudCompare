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

#include "../include/LasVlr.h"

// Local
#include "../include/CopcLoader.h"

// qCC_db
#include <ccPointCloud.h>

// Qt
#include <QtGlobal>

// System
#include <algorithm>
#include <cstring>
#include <limits>

static const quint64 ROBUST_ESF_SERIALIZATION_MARKER = std::numeric_limits<quint64>::max();

QDataStream& operator<<(QDataStream& arch, const LasVlr& object)
{
	arch << static_cast<quint64>(object.vlrs.size());
	for (const laszip_vlr_struct& v : object.vlrs)
	{
		arch << v.reserved;
		arch.writeRawData(v.user_id, 16 * sizeof(laszip_CHAR));
		arch << v.record_id;
		arch << v.record_length_after_header;
		arch.writeRawData(v.description, 32 * sizeof(laszip_CHAR));
		arch.writeRawData(reinterpret_cast<const char*>(v.data), v.record_length_after_header);
	}

	arch << ROBUST_ESF_SERIALIZATION_MARKER;

	arch << static_cast<quint64>(object.extraScalarFields.size());
	for (const LasExtraScalarField& e : object.extraScalarFields)
	{
		arch << e; // should now be robust to future changes...
	}
	return arch;
}

QDataStream& operator>>(QDataStream& arch, LasVlr& object)
{
	quint64 vlrSize = 0;
	arch >> vlrSize;
	object.vlrs.reserve(vlrSize);
	for (quint64 i = 0; i < vlrSize; ++i)
	{
		laszip_vlr_struct v;
		arch >> v.reserved;
		arch.readRawData(reinterpret_cast<char*>(v.user_id), 16 * sizeof(laszip_CHAR));
		arch >> v.record_id;
		arch >> v.record_length_after_header;
		arch.readRawData(reinterpret_cast<char*>(v.description), 32 * sizeof(laszip_CHAR));
		{
			v.data = new laszip_U8[v.record_length_after_header]; // released by ~LasVlr
			arch.readRawData(reinterpret_cast<char*>(v.data), v.record_length_after_header);
		}
		object.vlrs.push_back(v);
	}

	quint64 extraScalarFieldCount = 0;
	arch >> extraScalarFieldCount;

	bool robustSerialization = (extraScalarFieldCount == ROBUST_ESF_SERIALIZATION_MARKER);
	if (robustSerialization)
	{
		// read the real count of extra scalar fields
		arch >> extraScalarFieldCount;
	}
	std::optional<bool> pre2026SEP28;
	bool                hasNextBuffer = false;
	char                tempBuffer[296]; // outside of the loop, as it may contain the start of the next field

	object.extraScalarFields.reserve(extraScalarFieldCount);
	for (quint64 i = 0; i < extraScalarFieldCount; ++i)
	{
		LasExtraScalarField e;
		if (robustSerialization)
		{
			arch >> e;
		}
		else
		{
			// we need to keep it for backward compatibility with old BIN files
			if (!pre2026SEP28.has_value())
			{
				// the first time, we need to determine if it was pre 2026SEP28 or post 2026SEP28
				// because the LasExtraScalarField class size changed at this date...
				qint64 readBytes = arch.readRawData(tempBuffer, 296);
				if (readBytes < 296)
				{
					if (readBytes < 272)
					{
						ccLog::Warning(QString("[LAS] Unexpected Extra Scalar Field size: %1").arg(readBytes));
						assert(false);
						return arch;
					}
					pre2026SEP28 = true;
				}
				else
				{
					unsigned dataType = 0;
					memcpy(&dataType, tempBuffer + 272, sizeof(dataType));
					if (extraScalarFieldCount > 1)
					{
						// probably the start of the next extra scalar field
						pre2026SEP28  = (dataType > 0 && dataType < 31); // see LasExtraScalarField::DataTypeFromValue
						hasNextBuffer = pre2026SEP28.value();
					}
					else
					{
						pre2026SEP28 = (dataType > 0);
					}
				}
			}
			else if (hasNextBuffer)
			{
				assert(pre2026SEP28);
				// move the end of the buffer at the beginning
				qint64 remainder = 24; // = 296 - 272
				memcpy(tempBuffer, tempBuffer + 272, remainder);
				// read the remaing bytes
				arch.readRawData(tempBuffer + remainder, 272 - remainder);
				hasNextBuffer = false;
			}
			else
			{
				qint64 len = pre2026SEP28.value() ? 272 : 296;
				arch.readRawData(tempBuffer, len);
			}

			// we need to copy the data into the correct fields of the LasExtraScalarField object,
			// because the class size changed in 2026SEP28
			if (pre2026SEP28.value())
			{
				reinterpret_cast<LasExtraScalarFieldPre2026SEP28*>(tempBuffer)->ToLasExtraScalarField(e);
			}
			else
			{
				reinterpret_cast<LasExtraScalarFieldPost2026SEP28*>(tempBuffer)->ToLasExtraScalarField(e);
			}
		}
		object.extraScalarFields.push_back(e);
	}

	return arch;
}

LasVlr::LasVlr(const laszip_header& header)
{
	const auto vlrShouldBeCopied = [](const laszip_vlr_struct& vlr)
	{
		// Currently, we avoid copying back the COPC VLR (due to potential modifications to the file)
		return !LasDetails::IsLaszipVlr(vlr) && !LasDetails::IsExtraBytesVlr(vlr) && !copc::CopcLoader::IsCOPCVlr(vlr);
	};

	ptrdiff_t numVlrs = std::count_if(header.vlrs, header.vlrs + header.number_of_variable_length_records, vlrShouldBeCopied);
	if (numVlrs > 0)
	{
		vlrs.resize(numVlrs);
		laszip_U32 j = 0;
		for (laszip_U32 i = 0; i < header.number_of_variable_length_records; ++i)
		{
			if (vlrShouldBeCopied(header.vlrs[i]))
			{
				LasDetails::CloneVlrInto(header.vlrs[i], vlrs[j]);
				j++;
			}
		}
	}
}

LasVlr& LasVlr::operator=(LasVlr rhs)
{
	LasVlr::Swap(*this, rhs);
	return *this;
}

LasVlr::LasVlr(const LasVlr& rhs)
    : extraScalarFields(rhs.extraScalarFields)
{
	if (rhs.numVlrs() != 0)
	{
		vlrs.resize(rhs.numVlrs());
		for (laszip_U32 i = 0; i < rhs.numVlrs(); ++i)
		{
			LasDetails::CloneVlrInto(rhs.vlrs[i], vlrs[i]);
		}
	}
}

LasVlr::~LasVlr()
{
	// the VLR data buffers belong to this object (allocated by CloneVlrInto or operator>>)
	for (laszip_vlr_struct& vlr : vlrs)
	{
		delete[] vlr.data;
	}
}

void LasVlr::Swap(LasVlr& lhs, LasVlr& rhs) noexcept
{
	std::swap(lhs.vlrs, rhs.vlrs);
	std::swap(lhs.extraScalarFields, rhs.extraScalarFields);
}
